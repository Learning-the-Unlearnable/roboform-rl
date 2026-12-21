import numpy as np
import cadquery as cq
import pinocchio as pin
import meshcat
import meshcat.geometry as g

def inverse_kinematics(x, z, l1, l2):
    """Calculate joint configurations for a 2-DOF arm."""

    cos_q2 = (
        x**2 + z**2 - l1**2 - l2**2
    ) / (2 * l1 * l2)

    if cos_q2 < -1 - 1e-9 or cos_q2 > 1 + 1e-9:
        return []

    cos_q2 = np.clip(cos_q2, -1.0, 1.0)

    solutions = []

    for q2 in [np.arccos(cos_q2), -np.arccos(cos_q2)]:
        q1 = (
            np.arctan2(-z, x)
            - np.arctan2(
                l2 * np.sin(q2),
                l1 + l2 * np.cos(q2),
            )
        )

        solutions.append(np.array([q1, q2]))

    return solutions

def create_link_inertia(length, width, thickness):
    """Create CAD geometry and calculate rigid-body inertia."""

    shape = cq.Workplane("XY").box(
        length * 1000,
        width * 1000,
        thickness * 1000,
    ).val()

    density = 2700.0
    mass = shape.Volume() / 1e9 * density

    com = np.array([length / 2, 0, 0])

    inertia = mass / 12 * np.diag([
        width**2 + thickness**2,
        length**2 + thickness**2,
        length**2 + width**2,
    ])

    return pin.Inertia(mass, com, inertia)


# Robot design parameters (SI units)

l1 = 0.35
l2 = 0.35
width = 0.04
thickness = 0.02
payload_mass = 1.0


# Create Pinocchio model

model = pin.Model()
model.gravity.linear = np.array([0., 0., -9.81])


# Shoulder joint

j1 = model.addJoint(
    0,
    pin.JointModelRY(),
    pin.SE3.Identity(),
    "shoulder",
)

model.appendBodyToJoint(
    j1,
    create_link_inertia(l1, width, thickness),
    pin.SE3.Identity(),
)


# Elbow joint

j2 = model.addJoint(
    j1,
    pin.JointModelRY(),
    pin.SE3(
        np.eye(3),
        np.array([l1, 0, 0]),
    ),
    "elbow",
)

model.appendBodyToJoint(
    j2,
    create_link_inertia(l2, width, thickness),
    pin.SE3.Identity(),
)


# Payload at the end effector

payload = pin.Inertia(
    payload_mass,
    np.array([l2, 0, 0]),
    np.zeros((3, 3)),
)

model.appendBodyToJoint(
    j2,
    payload,
    pin.SE3.Identity(),
)

data = model.createData()


# Joint configuration

q = np.deg2rad([-45, 70])


# Forward kinematics

pin.forwardKinematics(model, data, q)

placement = data.oMi[j2]

ee_position = (
    placement.translation
    + placement.rotation @ np.array([l2, 0, 0])
)


# Gravity compensation torques

torques = pin.computeGeneralizedGravity(
    model, data, q
)

print("Joint angles:", np.rad2deg(q))
print("End-effector:", ee_position)
print("Joint torque magnitudes:", np.abs(torques))


# Initialize MeshCat

viewer = meshcat.Visualizer()
viewer.open()


# Visualize robot links

for name, joint_id, length, color in [
    ("link1", j1, l1, 0x4488FF),
    ("link2", j2, l2, 0x22AA99),
]:
    viewer[name].set_object(
        g.Box([length, width, thickness]),
        g.MeshLambertMaterial(color=color),
    )

    transform = data.oMi[joint_id].homogeneous.copy()

    transform[:3, 3] += (
        transform[:3, :3]
        @ np.array([length / 2, 0, 0])
    )

    viewer[name].set_transform(transform)


# Visualize robot joints

for name, joint_id in [
    ("shoulder", j1),
    ("elbow", j2),
]:
    viewer[name].set_object(
        g.Sphere(0.025),
        g.MeshLambertMaterial(color=0x333333),
    )

    viewer[name].set_transform(
        data.oMi[joint_id].homogeneous
    )


# Visualize payload

viewer["payload"].set_object(
    g.Box([0.06, 0.06, 0.06]),
    g.MeshLambertMaterial(color=0xFF8800),
)

transform = np.eye(4)
transform[:3, 3] = ee_position

viewer["payload"].set_transform(transform)


# Visualize robot base

viewer["base"].set_object(
    g.Box([0.12, 0.12, 0.04]),
    g.MeshLambertMaterial(color=0x666666),
)

base_transform = np.eye(4)
base_transform[2, 3] = -0.02

viewer["base"].set_transform(base_transform)


# Keep viewer running

print("Viewer URL:", viewer.url())

input("Press Enter to close the viewer...")
