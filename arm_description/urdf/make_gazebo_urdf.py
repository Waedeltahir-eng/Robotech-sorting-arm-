#!/usr/bin/env python3
"""Make a Gazebo-ready copy of arm.urdf.xacro (the original is NOT touched).
Adds: inertial + collision to every link, a 'world' link fixed to base,
gravity off (joints are driven kinematically), colours, Gazebo plugins.
Usage: make_gazebo_urdf.py arm.urdf.xacro arm_gazebo.urdf.xacro
"""
import sys
import xml.etree.ElementTree as ET

XACRO = "http://www.ros.org/wiki/xacro"
ET.register_namespace("xacro", XACRO)

src, dst = sys.argv[1], sys.argv[2]
tree = ET.parse(src)
robot = tree.getroot()

links = list(robot.iter("link"))
joints = list(robot.iter("joint"))
children = {j.find("child").get("link") for j in joints if j.find("child") is not None}
roots = [l.get("name") for l in links if l.get("name") not in children]
root_link = roots[0]
print("root link:", root_link, "| links:", len(links), "| joints:", len(joints))

def colour_for(link):
    mats = [m.get("name", "").lower() for m in link.iter("material")]
    txt = " ".join(mats) + " " + link.get("name", "").lower()
    if "orange" in txt: return "Gazebo/Orange"
    if "white" in txt: return "Gazebo/White"
    if any(k in txt for k in ("dark", "black", "grey", "gray")): return "Gazebo/DarkGrey"
    return "Gazebo/Grey"

for link in links:
    if link.find("inertial") is None:
        ine = ET.SubElement(link, "inertial")
        ET.SubElement(ine, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(ine, "mass", value="0.3")
        ET.SubElement(ine, "inertia", ixx="0.001", ixy="0", ixz="0",
                      iyy="0.001", iyz="0", izz="0.001")
    if link.find("collision") is None and link.get("name") not in ("tool_tip", "camera_link"):
        for vis in link.findall("visual"):
            geom = vis.find("geometry")
            if geom is None:
                continue
            col = ET.SubElement(link, "collision")
            org = vis.find("origin")
            if org is not None:
                col.append(ET.fromstring(ET.tostring(org)))
            col.append(ET.fromstring(ET.tostring(geom)))
    g = ET.SubElement(robot, "gazebo", reference=link.get("name"))
    ET.SubElement(g, "material").text = colour_for(link)
    ET.SubElement(g, "gravity").text = "false"

# world link + fixed joint (arm is bolted to the world at its spawn pose)
robot.insert(0, ET.Element("link", name="world"))
wj = ET.Element("joint", name="world_to_base", type="fixed")
ET.SubElement(wj, "parent", link="world")
ET.SubElement(wj, "child", link=root_link)
ET.SubElement(wj, "origin", xyz="0 0 0", rpy="0 0 0")
robot.insert(1, wj)

movable = [j.get("name") for j in joints if j.get("type") in ("revolute", "prismatic", "continuous")]
print("movable joints:", movable)

g = ET.SubElement(robot, "gazebo")
p = ET.SubElement(g, "plugin", name="arm_joint_trajectory",
                  filename="libgazebo_ros_joint_pose_trajectory.so")
ros = ET.SubElement(p, "ros")
ET.SubElement(ros, "remapping").text = "set_joint_trajectory:=arm_trajectory"
ET.SubElement(p, "update_rate").text = "50"

p = ET.SubElement(g, "plugin", name="arm_joint_states",
                  filename="libgazebo_ros_joint_state_publisher.so")
ros = ET.SubElement(p, "ros")
ET.SubElement(p, "update_rate").text = "30"
for n in movable:
    ET.SubElement(p, "joint_name").text = n

ET.indent(tree, space="  ")
tree.write(dst, encoding="utf-8", xml_declaration=True)
print("written:", dst)
