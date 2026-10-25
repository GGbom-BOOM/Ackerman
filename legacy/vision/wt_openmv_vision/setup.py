from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup


setup(
    **generate_distutils_setup(
        packages=["wt_openmv_vision"],
        package_dir={"": "src"},
    )
)
