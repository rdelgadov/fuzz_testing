"""Example SMACH behavior used by the fuzz_testing demo.

The state names and userdata keys follow configuration/config.json of the
fuzz_testing repository (MOVESTATE, ROTATESTATE, FIND_PERSON, ASK_TO_SEAT,
GREAT). Three states contain a seeded bug of the kind reported in the paper
(data handling / behavior logic errors); the other states are correct. The
fuzzer should report errors only for the buggy states.
"""
import rospy
import smach

BUGGY_STATES = ("ROTATESTATE", "FIND_PERSON", "ASK_TO_SEAT")
CLEAN_STATES = ("INIT", "MOVESTATE", "GREAT")


class Init(smach.State):
    """No input keys: executed once by the fuzzer."""

    def __init__(self):
        smach.State.__init__(self, outcomes=["succeeded"])

    def execute(self, userdata):
        return "succeeded"


class MoveState(smach.State):
    """Correct: moves a distance and checks the 'moved' rosparam."""

    def __init__(self):
        smach.State.__init__(self, outcomes=["succeeded", "aborted"],
                             input_keys=["distance"])

    def execute(self, userdata):
        distance = float(userdata.distance)
        if distance <= 0.0:
            return "aborted"
        moved = rospy.get_param("moved", "n")
        return "succeeded" if moved == "y" else "aborted"


class RotateState(smach.State):
    """Bug: assumes the angle is below 360 degrees (IndexError otherwise)."""

    SECTORS = ["front", "left", "back", "right"]

    def __init__(self):
        smach.State.__init__(self, outcomes=["succeeded", "aborted"],
                             input_keys=["angle"])

    def execute(self, userdata):
        sector = self.SECTORS[int(userdata.angle) // 90]
        rospy.logdebug("rotating towards %s", sector)
        return "succeeded" if rospy.get_param("moved", "n") == "y" else "aborted"


class FindPerson(smach.State):
    """Bug: the 'failed' look direction is not handled (KeyError)."""

    HEAD_PAN = {"front": 0.0, "left": 1.2, "right": -1.2}

    def __init__(self):
        smach.State.__init__(self, outcomes=["succeeded"],
                             input_keys=["look_list"])

    def execute(self, userdata):
        angles = [self.HEAD_PAN[d] for d in userdata.look_list]
        rospy.logdebug("looking at %s", angles)
        return "succeeded"


class AskToSeat(smach.State):
    """Bug: assumes the recognised text always contains 'my name is'."""

    def __init__(self):
        smach.State.__init__(self, outcomes=["succeeded"],
                             input_keys=["input_text"])

    def execute(self, userdata):
        name = userdata.input_text.split("my name is ")[1]
        rospy.logdebug("please take a seat, %s", name)
        return "succeeded"


class Great(smach.State):
    """Correct: greets with whatever text it receives."""

    def __init__(self):
        smach.State.__init__(self, outcomes=["succeeded"],
                             input_keys=["input_text"])

    def execute(self, userdata):
        greeting = "Hello " + str(userdata.input_text).strip()
        rospy.logdebug(greeting)
        return "succeeded"


def build():
    """Build the example state machine."""
    sm = smach.StateMachine(outcomes=["done", "failed"])
    with sm:
        smach.StateMachine.add("INIT", Init(), transitions={"succeeded": "MOVESTATE"})
        smach.StateMachine.add("MOVESTATE", MoveState(),
                               transitions={"succeeded": "ROTATESTATE", "aborted": "failed"})
        smach.StateMachine.add("ROTATESTATE", RotateState(),
                               transitions={"succeeded": "FIND_PERSON", "aborted": "failed"})
        smach.StateMachine.add("FIND_PERSON", FindPerson(), transitions={"succeeded": "ASK_TO_SEAT"})
        smach.StateMachine.add("ASK_TO_SEAT", AskToSeat(), transitions={"succeeded": "GREAT"})
        smach.StateMachine.add("GREAT", Great(), transitions={"succeeded": "done"})
    return sm
