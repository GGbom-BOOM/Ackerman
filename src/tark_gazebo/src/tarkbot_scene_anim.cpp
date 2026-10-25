/*
 * 场景动画世界插件：红绿灯时序 + 行人沿斑马线往返。
 *
 * 红绿灯规则（见 worlds/tarkbot.world 里红绿灯模型的注释）：
 *   红灯 35s -> 黄灯 3s -> 绿灯 35s -> 红灯，循环。初始状态红灯。
 *
 * 行人规则：
 *   沿斑马线走到另一端，两端各静止 10s，然后往回走，循环。
 *
 * 为什么不用 Gazebo 自带的 libLedPlugin.so：
 *   本 world 的模型会让 LedPlugin 在 FlashLightSetting 构造函数里解引用空的
 *   Link（GetChildLink 返回空）直接崩溃；精简到单 link 也复现，而官方
 *   led_plugin_demo.world 正常。这里自己实现，发的消息与 LedPlugin 完全一样
 *   （~/visual 上的 gazebo::msgs::Visual，改 material 的 ambient/diffuse/
 *   specular/emissive），但时序和容错由自己控制。
 *   注意 Gazebo Classic **没有** SetVisualProperties 服务（只有
 *   SetLightProperties，那是给 <light> 灯源的），改视觉材质只能走 ~/visual。
 *
 * 行人怎么动：
 *   行人模型是 static、无碰撞的，这里用 Model::SetWorldPose 直接改世界位姿，
 *   每 20ms 更新一次，视觉上连续。不改成 dynamic —— 一旦有质量和碰撞，行人
 *   会和车互相顶，改变比赛物理环境。
 *
 * 所有可调参数都写在 world 的 <plugin> 块里，见 tarkbot.world 末尾；
 * 本文件只负责解析和执行，不另抄一份几何常数。
 */

#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <ignition/math/Color.hh>
#include <ignition/math/Pose3.hh>

namespace tark_gazebo
{

namespace
{
//行人位姿更新周期 [s]。物理步长 1ms，没必要每个物理步都挪一遍。
const double kPedUpdatePeriod = 0.02;

//灯色定期重发周期 [s]。状态变化时立即发；平时每秒重发一次，
//这样启动后才连上的 gzclient 也能在一秒内看到正确的灯色。
const double kLightRefreshPeriod = 1.0;
}

class TarkbotSceneAnim : public gazebo::WorldPlugin
{
public:
    TarkbotSceneAnim()
        : light_ok_(true),
          red_duration_(35.0),
          yellow_duration_(3.0),
          green_duration_(35.0),
          last_light_state_(-1),
          last_light_publish_(0.0),
          last_ped_update_(-1.0)
    {
    }

    void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override
    {
        world_ = world;

        //~/visual 的订阅者是 gzclient 的 rendering::Scene。节点用 world 名初始化，
        //与 LedPlugin 一致，最终话题是 /gazebo/<world>/visual。
        gazebo::transport::NodePtr node(new gazebo::transport::Node());
        node->Init(world->Name());
        visual_pub_ = node->Advertise<gazebo::msgs::Visual>("~/visual");

        LoadTrafficLight(sdf);
        LoadPedestrians(sdf);

        update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
            std::bind(&TarkbotSceneAnim::OnUpdate, this, std::placeholders::_1));

        gzmsg << "TarkbotSceneAnim: loaded, traffic light "
              << (light_ok_ ? "enabled" : "disabled")
              << ", pedestrians " << pedestrians_.size() << std::endl;
    }

private:
    //一盏灯在"亮"和"灭"两种状态下的材质颜色。
    //灭灯保留一点底色，否则灯珠在灯箱里变成一个纯黑洞，看不出是哪个灯位。
    struct LampColors
    {
        ignition::math::Color ambient;
        ignition::math::Color diffuse;
        ignition::math::Color specular;
        ignition::math::Color emissive;
    };

    struct Pedestrian
    {
        std::string model_name;
        gazebo::physics::ModelPtr model;
        double ax, ay;      //端点 A（起点端）
        double bx, by;      //端点 B（对面端）
        double dwell;       //每端静止时间 [s]
        double speed;       //行走速度 [m/s]
        double phase;       //时间相位 [s]，用来错开多个行人
        double travel;      //单程耗时 [s]
        double cycle;       //往返一个周期 [s]
    };

    template<typename T>
    static T Param(const sdf::ElementPtr &sdf, const std::string &name, const T &default_value)
    {
        return sdf->HasElement(name) ? sdf->Get<T>(name) : default_value;
    }

    //-------------------- 红绿灯 --------------------
    void LoadTrafficLight(const sdf::ElementPtr &sdf)
    {
        red_duration_    = Param(sdf, "red_duration", red_duration_);
        yellow_duration_ = Param(sdf, "yellow_duration", yellow_duration_);
        green_duration_  = Param(sdf, "green_duration", green_duration_);

        //红绿灯的模型/link/visual 名字与 world 里保持一致；改名要两边一起改。
        const std::string model_name = Param<std::string>(sdf, "traffic_light_model", "traffic_light");
        light_model_ = world_->ModelByName(model_name);

        if (!light_model_)
        {
            gzerr << "TarkbotSceneAnim: traffic light model <" << model_name
                  << "> not found, traffic light animation disabled" << std::endl;
            light_ok_ = false;
            return;
        }

        const char *link_names[3] = {"lamp_red", "lamp_yellow", "lamp_green"};
        for(int i = 0; i < 3; ++i)
        {
            lamps_[i] = light_model_->GetLink(link_names[i]);

            if(!lamps_[i])
            {
                gzerr << "TarkbotSceneAnim: link <" << link_names[i]
                      << "> not found in traffic light model, animation disabled" << std::endl;
                light_ok_ = false;
                return;
            }
        }
    }

    static const LampColors &OnColor(int index)
    {
        static const LampColors colors[3] = {
            //红
            {ignition::math::Color(0.85f, 0.06f, 0.06f, 1.0f),
             ignition::math::Color(1.00f, 0.12f, 0.12f, 1.0f),
             ignition::math::Color(0.35f, 0.05f, 0.05f, 1.0f),
             ignition::math::Color(0.75f, 0.03f, 0.03f, 1.0f)},
            //黄
            {ignition::math::Color(0.80f, 0.60f, 0.05f, 1.0f),
             ignition::math::Color(1.00f, 0.80f, 0.10f, 1.0f),
             ignition::math::Color(0.35f, 0.28f, 0.03f, 1.0f),
             ignition::math::Color(0.70f, 0.50f, 0.02f, 1.0f)},
            //绿
            {ignition::math::Color(0.05f, 0.60f, 0.12f, 1.0f),
             ignition::math::Color(0.10f, 0.95f, 0.20f, 1.0f),
             ignition::math::Color(0.03f, 0.30f, 0.06f, 1.0f),
             ignition::math::Color(0.02f, 0.70f, 0.12f, 1.0f)}
        };

        return colors[index];
    }

    static const LampColors &OffColor(int index)
    {
        static const LampColors colors[3] = {
            //红
            {ignition::math::Color(0.10f, 0.02f, 0.02f, 1.0f),
             ignition::math::Color(0.14f, 0.03f, 0.03f, 1.0f),
             ignition::math::Color(0.00f, 0.00f, 0.00f, 1.0f),
             ignition::math::Color(0.00f, 0.00f, 0.00f, 1.0f)},
            //黄
            {ignition::math::Color(0.09f, 0.07f, 0.02f, 1.0f),
             ignition::math::Color(0.12f, 0.10f, 0.03f, 1.0f),
             ignition::math::Color(0.00f, 0.00f, 0.00f, 1.0f),
             ignition::math::Color(0.00f, 0.00f, 0.00f, 1.0f)},
            //绿
            {ignition::math::Color(0.02f, 0.08f, 0.04f, 1.0f),
             ignition::math::Color(0.03f, 0.12f, 0.05f, 1.0f),
             ignition::math::Color(0.00f, 0.00f, 0.00f, 1.0f),
             ignition::math::Color(0.00f, 0.00f, 0.00f, 1.0f)}
        };

        return colors[index];
    }

    void PublishLamp(int index, bool on)
    {
        //Link::visuals 里存的就是解析好的 msgs::Visual，name / id / parent_name /
        //transparency 都填好了，与 LedPlugin 发出去的一致；只改材质。
        //注意：GetVisualMessage("v") 按**完整名字**匹配（"traffic_light::lamp_red::v"），
        //传短名字 "v" 会匹配不到返回空消息——每个灯珠 link 只有一个 visual，
        //直接从 Visuals() 里取，不依赖名字写法。
        const auto &visuals = lamps_[index]->Visuals();

        if(visuals.empty())
        {
            gzerr << "TarkbotSceneAnim: link <" << lamps_[index]->GetScopedName()
                  << "> has no visual, traffic light animation disabled" << std::endl;
            light_ok_ = false;
            return;
        }

        gazebo::msgs::Visual msg = visuals.begin()->second;
        const LampColors &color = on ? OnColor(index) : OffColor(index);
        gazebo::msgs::Material *material = msg.mutable_material();

        gazebo::msgs::Set(material->mutable_ambient(),  color.ambient);
        gazebo::msgs::Set(material->mutable_diffuse(),  color.diffuse);
        gazebo::msgs::Set(material->mutable_specular(), color.specular);
        gazebo::msgs::Set(material->mutable_emissive(), color.emissive);

        visual_pub_->Publish(msg);
    }

    //state: 0=红, 1=黄, 2=绿
    void ApplyTrafficLight(int state)
    {
        if(!light_ok_)
        {
            return;
        }

        for(int i = 0; i < 3; ++i)
        {
            PublishLamp(i, i == state);
        }
    }

    void UpdateTrafficLight(double now)
    {
        if(!light_ok_)
        {
            return;
        }

        const double cycle = red_duration_ + yellow_duration_ + green_duration_;

        if(cycle <= 0.0)
        {
            return;
        }

        const double t = std::fmod(now, cycle);
        int state = 2;

        if(t < red_duration_)
        {
            state = 0;
        }
        else if(t < red_duration_ + yellow_duration_)
        {
            state = 1;
        }

        if(state != last_light_state_ || now - last_light_publish_ >= kLightRefreshPeriod)
        {
            ApplyTrafficLight(state);
            last_light_state_ = state;
            last_light_publish_ = now;
        }
    }

    //-------------------- 行人 --------------------
    void LoadPedestrians(const sdf::ElementPtr &sdf)
    {
        if(!sdf->HasElement("pedestrian"))
        {
            return;
        }

        for(sdf::ElementPtr elem = sdf->GetElement("pedestrian"); elem;
            elem = elem->GetNextElement("pedestrian"))
        {
            Pedestrian ped;
            ped.model_name = Param<std::string>(elem, "model", "");
            ped.ax    = Param(elem, "start_x", 0.0);
            ped.ay    = Param(elem, "start_y", 0.0);
            ped.bx    = Param(elem, "end_x", 0.0);
            ped.by    = Param(elem, "end_y", 0.0);
            ped.dwell = Param(elem, "dwell", 10.0);
            ped.speed = Param(elem, "speed", 0.12);
            ped.phase = Param(elem, "phase", 0.0);

            ped.model = world_->ModelByName(ped.model_name);
            if(!ped.model)
            {
                gzerr << "TarkbotSceneAnim: pedestrian model <" << ped.model_name
                      << "> not found, skipped" << std::endl;
                continue;
            }

            const double dx = ped.bx - ped.ax;
            const double dy = ped.by - ped.ay;
            const double distance = std::sqrt(dx * dx + dy * dy);

            if(distance < 1e-6 || ped.speed <= 0.0)
            {
                gzerr << "TarkbotSceneAnim: pedestrian model <" << ped.model_name
                      << "> has zero path length or speed, skipped" << std::endl;
                continue;
            }

            ped.travel = distance / ped.speed;
            ped.cycle  = 2.0 * (ped.dwell + ped.travel);
            pedestrians_.push_back(ped);
        }
    }

    void UpdatePedestrian(Pedestrian &ped, double now)
    {
        double t = std::fmod(now + ped.phase, ped.cycle);

        if(t < 0.0)
        {
            t += ped.cycle;
        }

        const double dx = ped.bx - ped.ax;
        const double dy = ped.by - ped.ay;
        const double yaw_ab = std::atan2(dy, dx);   //A -> B 的朝向
        const double yaw_ba = std::atan2(-dy, -dx); //B -> A 的朝向
        const double t_arrive_b = ped.dwell + ped.travel;
        const double t_arrive_a = 2.0 * ped.dwell + ped.travel;

        double x = ped.ax;
        double y = ped.ay;
        double yaw = yaw_ab;

        if(t < ped.dwell)
        {
            //在 A 端静止，面朝 B
            x = ped.ax;
            y = ped.ay;
            yaw = yaw_ab;
        }
        else if(t < t_arrive_b)
        {
            //A -> B
            const double s = (t - ped.dwell) / ped.travel;
            x = ped.ax + s * dx;
            y = ped.ay + s * dy;
            yaw = yaw_ab;
        }
        else if(t < t_arrive_a)
        {
            //在 B 端静止，面朝 A
            x = ped.bx;
            y = ped.by;
            yaw = yaw_ba;
        }
        else
        {
            //B -> A
            const double s = (t - t_arrive_a) / ped.travel;
            x = ped.bx - s * dx;
            y = ped.by - s * dy;
            yaw = yaw_ba;
        }

        //static 模型直接改世界位姿；notify/publish 都开，GUI 才能看到。
        ped.model->SetWorldPose(ignition::math::Pose3d(x, y, 0.0, 0.0, 0.0, yaw), true, true);
    }

    void OnUpdate(const gazebo::common::UpdateInfo &info)
    {
        const double now = info.simTime.Double();

        UpdateTrafficLight(now);

        if(last_ped_update_ >= 0.0 && now - last_ped_update_ < kPedUpdatePeriod)
        {
            return;
        }

        last_ped_update_ = now;

        for(std::size_t i = 0; i < pedestrians_.size(); ++i)
        {
            UpdatePedestrian(pedestrians_[i], now);
        }
    }

    //-------------------- 状态 --------------------
    gazebo::physics::WorldPtr world_;
    gazebo::transport::PublisherPtr visual_pub_;
    gazebo::event::ConnectionPtr update_conn_;

    gazebo::physics::ModelPtr light_model_;
    gazebo::physics::LinkPtr lamps_[3];
    bool light_ok_;
    double red_duration_;
    double yellow_duration_;
    double green_duration_;
    int last_light_state_;
    double last_light_publish_;

    std::vector<Pedestrian> pedestrians_;
    double last_ped_update_;
};

} //namespace tark_gazebo

GZ_REGISTER_WORLD_PLUGIN(tark_gazebo::TarkbotSceneAnim)
