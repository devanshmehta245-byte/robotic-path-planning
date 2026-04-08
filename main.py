import pybullet as p
import pybullet_data
import time

# ---------------- SETUP ----------------
p.connect(p.GUI, options="--opengl2")
p.setAdditionalSearchPath(pybullet_data.getDataPath())

p.loadURDF("plane.urdf")

# FIXED BASE (IMPORTANT)
robot = p.loadURDF("kuka_iiwa/model.urdf", [0, 0, 0], useFixedBase=True)

# Camera (VERY IMPORTANT)
p.resetDebugVisualizerCamera(
    cameraDistance=1.5,
    cameraYaw=50,
    cameraPitch=-35,
    cameraTargetPosition=[0.3, 0, 0.3]
)

# Reset joints
for i in range(p.getNumJoints(robot)):
    p.resetJointState(robot, i, 0)

end_effector_index = 6

# Objects
container_pos = [0.3, 0.2, 0.05]
pan_pos = [0.6, 0.0, 0.02]

container = p.loadURDF("cube.urdf", container_pos, globalScaling=0.1)
pan = p.loadURDF("cube.urdf", pan_pos, globalScaling=0.3)

p.setGravity(0, 0, -9.8)

# ---------------- FUNCTIONS ----------------

def move_to(target_pos, steps=150):
    for _ in range(steps):
        joint_angles = p.calculateInverseKinematics(
            robot,
            end_effector_index,
            target_pos
        )

        for i in range(7):
            p.setJointMotorControl2(
                robot,
                i,
                p.POSITION_CONTROL,
                targetPosition=joint_angles[i],
                force=500
            )

        p.stepSimulation()
        time.sleep(1/240)


def attach_object(obj_id):
    return p.createConstraint(
        parentBodyUniqueId=robot,
        parentLinkIndex=end_effector_index,
        childBodyUniqueId=obj_id,
        childLinkIndex=-1,
        jointType=p.JOINT_FIXED,
        jointAxis=[0, 0, 0],
        parentFramePosition=[0, 0, 0],
        childFramePosition=[0, 0, 0]
    )


def detach_object(cid):
    p.removeConstraint(cid)


# ---------------- WAYPOINTS ----------------

pre_grasp = [0.3, 0.2, 0.3]
grasp = [0.3, 0.2, 0.1]
lift = [0.3, 0.2, 0.9]

above_pan = [0.6, 0.0, 0.9]
pour_pos = [0.6, 0.0, 0.25]

# ---------------- EXECUTION ----------------

# Move to container
move_to(pre_grasp)
move_to(grasp)

# Attach object
cid = attach_object(container)

# Lift
move_to(lift)

# Move to pan
move_to(above_pan)
move_to(pour_pos)

# Simulate pour (simple pause)
time.sleep(2)

# Return
move_to(above_pan)
move_to(lift)
move_to(grasp)

# Release
detach_object(cid)

# Retreat
move_to(pre_grasp)

# Keep running
while True:
    p.stepSimulation()
    time.sleep(1/240)