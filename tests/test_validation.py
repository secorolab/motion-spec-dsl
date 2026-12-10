# SPDX-License-Identifier: MPL-2.0
"""One rejection per concept: an edit to a valid model that validation must refuse."""

from __future__ import annotations

import pytest
from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib import Graph
from rdflib.collection import Collection
from rdflib.namespace import RDF
from support import (
    BASE,
    CTRL,
    EXEC,
    HOLD,
    MODELS,
    MONITOR,
    POSE_TABLE_TOP,
    SPEC,
    TOPICS,
    TWIST,
)
from textx.exceptions import TextXError

from motion_spec_dsl.langs import motion_spec_metamodel
from motion_spec_dsl.rdf.dataset import create_motion_spec_model_graph
from motion_spec_dsl.vocab import AGN, EST, QUDT_SCHEMA, SLV_EXT

PICK = MODELS / "01_pick_and_place" / "pick_and_place.robmot"
ARC = MODELS / "06_arc_tracing_with_admittance" / "arc_tracing_with_admittance.robmot"
MODES = MODELS / "09_pick_and_place_control_modes" / "pick_and_place_control_modes.robmot"
IVK = "            algorithm: ivk\n"
ESTIMATED = """,
        wrench press-wrench {
            measured,
            ref-point:      <ft_tree.wrist_ft_body.wrist_ft_site>,
            as-seen-by:     <kinova.base_link.base_link_origin>,
            estimated-from: <agents.arm1> { gain: 30.0 Hz, filter: 0.5 }%s
        }"""
PRESS_WRENCH = """,
        wrench press-wrench {
            commanded,
            of:         <gripper.base.pinch>,
            ref-point:  <gripper.base.pinch>,
            as-seen-by: <kinova.base_link.base_link_origin>
        }"""


AFTER_SPEC = f"{SPEC},\n        "
AFTER_HOLD = f"{HOLD},\n        "
AFTER_CTRL = f"{CTRL},\n        "


REJECTIONS = [
    pytest.param(BASE, [("settled-z:", "hold-position:")], "hold-position", id="constraint_name_reused"),
    pytest.param(
        BASE, [(MONITOR, "violated { flag: settled },")], "belongs in satisfied", id="monitor_flag"
    ),
    pytest.param(
        ARC,
        [("deadband: 1.0 N\n", "deadband: 1.0 N,\n                release-threshold: 2.0 N\n")],
        "release-threshold 2.0 must not exceed deadband 1.0",
        id="admittance_release_above_deadband",
    ),
    pytest.param(
        BASE, [(TWIST, TWIST + ESTIMATED % "")], "names no re-tare-on", id="estimate_never_retared"
    ),
    pytest.param(
        BASE,
        [(EXEC, TOPICS + EXEC), (MONITOR, "violated { publish: FALSE to <ros.publishers.settled> },")],
        "author the satisfied publish too",
        id="violated_only_publish",
    ),
    pytest.param(
        BASE,
        [(SPEC, AFTER_SPEC + "length sum-bad = <shared.spec.satisfied-band> + <shared.world.twist-ee-base>.linvel.z")],
        "different kinds of quantity",
        id="expression_adds_two_kinds",
    ),
    pytest.param(
        BASE,
        [(SPEC, AFTER_SPEC + "length bad-mul = <shared.world.pose-ee-base>.position * 2.0 1")],
        "geometry kind",
        id="expression_multiplies_a_geometry_kind",
    ),
    pytest.param(
        BASE,
        [
            (TWIST, TWIST + PRESS_WRENCH),
            (SPEC, AFTER_SPEC + "force f-lo = -1.0 N,\n        force f-hi = 1.0 N,\n        length arm = 1.0 m"),
            (
                HOLD,
                "hold-position: keeping (<shared.world.press-wrench>.force.z * <spec.arm> / "
                "<shared.world.pose-ee-base>.position.x) outside <spec.f-lo> and <spec.f-hi>",
            ),
        ],
        "divides by a term the motion moves",
        id="controlled_expression_dividing_by_a_moved_term",
    ),
    pytest.param(
        BASE,
        [
            (
                TWIST,
                TWIST + ",\n        pose pose-ee-table {\n"
                "            of:         <gripper.base.pinch>,\n"
                "            wrt:        <table.table_top>,\n"
                "            as-seen-by: <gripper.base.pinch>\n        }",
            ),
            (SPEC, AFTER_SPEC +
                "direction tool-up { as-seen-by: <gripper.base.pinch> } = (0, 0, -1),\n"
                "        direction table-up { as-seen-by: <table.table_top> } = (0, 0, 1),\n"
                "        angle align-band = 0.05 rad"
            ),
            (HOLD, AFTER_HOLD +
                "align: keeping angle between <shared.spec.tool-up> and <shared.spec.table-up>"
                " equal to 0 rad within <shared.spec.align-band>"
            ),
            (CTRL, AFTER_CTRL + "pid ctrl-align { constraint: <home.align>, Kp: 120, Ki: 50, Kd: 80, decay: 0 }"),
        ],
        "answers in the frame the pose is seen by",
        id="angle_reads_a_pose_seen_by_another_frame",
    ),
    pytest.param(
        BASE,
        [
            (SPEC, AFTER_SPEC + 
                "direction tool-up { as-seen-by: <gripper.base.pinch> } = (0, 0, -1),\n"
                "        direction diag-up { as-seen-by: <kinova.base_link.base_link_origin> }"
                " = (0.7071, 0.7071, 0),\n        angle align-band = 0.05 rad"
            ),
            (HOLD, AFTER_HOLD + 
                "align: keeping angle between <shared.spec.tool-up> and <shared.spec.diag-up>"
                " equal to 0 rad within <shared.spec.align-band>"
            ),
            (CTRL, AFTER_CTRL + "pid ctrl-align { constraint: <home.align>, Kp: 120, Ki: 50, Kd: 80, decay: 0 }"),
        ],
        "signed unit frame axis",
        id="zero_angle_off_a_frame_axis",
    ),
    pytest.param(
        BASE,
        [
            (TWIST, TWIST + POSE_TABLE_TOP),
            (SPEC, AFTER_SPEC + 
                "direction rail-axis { as-seen-by: <kinova.base_link.base_link_origin> } = (1, 0, 0),\n"
                "        line rail { of: <table.table_top>, along: <shared.spec.rail-axis> }"
            ),
            (HOLD, AFTER_HOLD + "on-rail: keeping distance of <shared.world.pose-ee-base> from <shared.spec.rail> equal to 0 m"),
        ],
        "drives an unsigned distance to zero",
        id="unsigned_distance_to_zero",
    ),
    pytest.param(
        PICK,
        [
            (
                "<spec.approach-path> more than <spec.min-approach-speed>",
                "<spec.approach-path> more than <spec.min-approach-speed>,\n"
                "        pinned: keeping <shared.world.pose-ee-base>.position equal to"
                " <spec.approach-path>.position",
            )
        ],
        "already follows",
        id="path_restated_as_setpoint",
    ),
    pytest.param(
        BASE,
        [(HOLD, HOLD.replace(" within <shared.spec.satisfied-band>", ""))],
        "states no band",
        id="equality_without_band",
    ),
    pytest.param(
        BASE,
        [("    handles: <home>", "    context { pre { length extra = 0.01 m } }\n    handles: <home>")],
        "declares a 'pre' context",
        id="handler_pre_context",
    ),
    pytest.param(
        BASE,
        [
            (
                EXEC,
                'ros (ns=app) {\n    publishers {\n        a: topic "/a" message "std_msgs/msg/Float64",\n    },\n'
                '    publishers {\n        b: topic "/b" message "std_msgs/msg/Float64",\n    },\n}\n\n' + EXEC,
            )
        ],
        "declares 'publishers' twice",
        id="ros_group_repeated",
    ),
    pytest.param(
        BASE,
        [
            (
                TWIST,
                f"{TWIST},\n        joint-position left {{ joint: <gripper.left_driver_joint> }}"
                ",\n        joint-position right { joint: <gripper.left_driver_joint> }",
            ),
            (HOLD, f"{AFTER_HOLD}gap: keeping (<shared.world.left> - <shared.world.right>) greater than 0.05 rad"),
            (CTRL, f"{AFTER_CTRL}pid ctrl-gap {{ constraint: <home.gap>, Kp: 1, Ki: 0, Kd: 0 }}"),
        ],
        "is a joint, which moves in no Cartesian direction",
        id="controlled_expression_over_joints",
    ),
    pytest.param(
        MODES,
        [(IVK, "            algorithm: ivk nso\n")],
        "requires target, weights",
        id="ivk_method_missing_required_setting",
    ),
]


@pytest.mark.parametrize(("model", "edits", "message"), REJECTIONS)
def test_an_invalid_model_is_rejected(model, edits, message) -> None:
    source = model.read_text()
    for old, new in edits:
        assert old in source, old
        source = source.replace(old, new, 1)
    with pytest.raises((TextXError, ValueError), match=message):
        create_motion_spec_model_graph(motion_spec_metamodel().model_from_str(source, file_name=str(model)), Graph())


def test_an_ivk_method_is_the_solver_with_the_settings_it_states() -> None:
    """A scalar is a dimensionless quantity, the iteration count an integer, task weights a list."""
    source = MODES.read_text().replace(
        IVK,
        "            algorithm: ivk wdls { damping-factor: 0.05, max-iterations: 300,"
        " task-space-weights: (1.0, 1.0, 1.0, 0.5, 0.5, 0.5) }\n",
        1,
    )
    model = motion_spec_metamodel().model_from_str(source, file_name=str(MODES))
    graph = create_motion_spec_model_graph(model, Graph())
    solver = graph.value(predicate=RDF.type, object=SLV_EXT.DampedLeastSquares)

    assert solver is not None
    for solver_type in (
        SLV_EXT.InverseVelocitySolver,
        SLV_EXT.WeightedLeastSquares,
        SLV_EXT.SingularValueDecomposition,
        SLV_EXT.IterationLimited,
    ):
        assert (solver, RDF.type, solver_type) in graph
    assert (solver, RDF.type, SLV_EXT.PseudoInverse) not in graph
    assert (solver, RDF.type, SLV_EXT.SingularValueTruncation) not in graph
    damping = graph.value(solver, SLV_EXT["damping-factor"])
    assert graph.value(damping, QUDT_SCHEMA.value).toPython() == 0.05
    assert graph.value(solver, SLV_EXT["max-iterations"]).toPython() == 300
    weights = Collection(graph, graph.value(solver, SLV_EXT["task-space-weights"]))
    assert [weight.toPython() for weight in weights] == [1.0, 1.0, 1.0, 0.5, 0.5, 0.5]


def test_an_estimated_wrench_names_its_observer() -> None:
    """The observer is a node of its own: one agent, a gain in Hz, a dimensionless filter."""
    source = BASE.read_text().replace(
        TWIST, TWIST + ESTIMATED % ",\n            re-tare-on:     { <aas.E_HOME_SETTLED> }", 1
    )
    model = motion_spec_metamodel().model_from_str(source, file_name=str(BASE))
    graph = create_motion_spec_model_graph(model, Graph())
    wrench = next(s for s in graph.subjects() if str(s).endswith("/world/press-wrench"))
    observer = graph.value(wrench, EST["estimated-by"])

    assert (observer, RDF.type, EST.MomentumObserver) in graph
    assert str(graph.value(observer, AGN["of-agent"])).endswith("/arm1")
    gain = graph.value(observer, EST["estimation-gain"])
    assert (graph.value(gain, QUDT_SCHEMA.value).toPython(), graph.value(gain, QUDT_SCHEMA.unit)) == (
        30.0,
        QUDT_UNIT.HZ,
    )
    filter_ = graph.value(observer, EST["filter-constant"])
    assert (
        graph.value(filter_, QUDT_SCHEMA.value).toPython(),
        graph.value(filter_, QUDT_SCHEMA.unit),
    ) == (0.5, QUDT_UNIT.UNITLESS)
