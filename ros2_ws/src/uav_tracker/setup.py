from glob import glob
from setuptools import setup

package_name = "uav_tracker"
setup(
    name=package_name, version="0.1.0", packages=[package_name],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"]),
                ("share/" + package_name + "/launch", glob("launch/*.py"))],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": [
        "tracker_node = uav_tracker.tracker_node:main",
        "ugv_sim_node = uav_tracker.ugv_sim_node:main"]},
)
