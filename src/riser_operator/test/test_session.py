import shlex

from riser_operator.session import Observation, Selection, Target


def test_masks_and_reserved_modes():
    target = Target()
    for mode, axes in (("footplate", ("bottom",)), ("ml", ("hip", "torso")),
                       ("backboard", ("top",))):
        selection = Selection((mode,), (1,))
        assert selection.axes == axes
        assert "enabled_axes:=" + ",".join(axes) in selection.launch(target, "test")
        assert "wrench_input:=false" in selection.launch(target, "test")
    assert Selection(("ml",), (1,)).error(Target("riserms"))
    assert Selection(("footplate", "ml"), (1, 1)).error(target)
    assert Selection(("footplate",), (-1,)).error(target)


def test_ssh_argv_preserves_arguments():
    command = ["printf", "%s", "a b; $(touch bad) '"]
    argv = Target("riserms").argv(command, 42)
    assert argv[:2] == ["ssh", "-o"]
    assert "BatchMode=yes" in argv
    shell, flag, script = shlex.split(argv[-1])
    assert (shell, flag) == ("bash", "-c")
    assert "ROS_DOMAIN_ID=42" in script
    assert shlex.split(script.split(" && exec ", 1)[1]) == command


def test_observation_requires_matching_fresh_unique_graph():
    obs = Observation()
    obs.description('''<robot operator_session="abc"><ros2_control>
      <hardware><plugin>riser_gazebo/AngularSystem</plugin></hardware>
      <gpio name="bottom_motor"><command_interface name="velocity"/></gpio>
      <joint name="top_motor"><state_interface name="position"/></joint>
      </ros2_control></robot>''')
    obs.graph_unique = True
    obs.feedback_at = obs.graph_at = 10
    assert obs.axes == {"bottom"}
    assert obs.matched(Target(), "abc", 10.5)
    assert not obs.matched(Target(), "other", 10.5)
    assert not obs.matched(Target("riserms"), "", 10.5)
    assert not obs.matched(Target(), "abc", 12)
    obs.graph_unique = False
    assert not obs.matched(Target(), "abc", 10.5)
