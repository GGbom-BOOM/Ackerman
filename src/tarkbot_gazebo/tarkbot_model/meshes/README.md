# meshes

`../robot.urdf` 引用的 43 个 STL 网格，`part_001_solid_001.stl` ~ `part_043_solid_043.stl`。

- 二进制 STL，由 SolidWorks 导出，**按毫米建模**，故 URDF 中统一带 `scale="0.001 0.001 0.001"`。
- 各网格所属 link、位姿已在 URDF 中写好，单独改动本目录的文件不会影响装配位置。
- 车轮外径实测 66.36 mm（半径 0.03318 m），`base_footprint_joint` 的高度即由此反算。
