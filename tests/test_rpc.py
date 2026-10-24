import pytest

from lib.rpc import AgvPosition, Confirm, Error, Part, Program, Say, State


def test_confirm_wire_format():
    assert Confirm(node_id="n23").model_dump_json(by_alias=True) == '{"nodeId":"n23"}'


def test_say_wire_format_and_validation():
    assert Say(text="hi").model_dump_json(by_alias=True) == '{"text":"hi"}'
    with pytest.raises(Exception):
        Say(text="")  # empty bubble is not a message
    with pytest.raises(Exception):
        Say(text="x" * 101)


def test_camel_case_wire_format():
    p = Program(program_id="t1", serial_number="rob",
                parts=[Part(op="rotate", deg=90.0),
                       Part(op="move", meters=1.0, node="n23"),
                       Part(op="grab", seconds=2.0)])
    d = p.wire()
    assert d["programId"] == "t1" and d["serialNumber"] == "rob"
    assert d["parts"][0] == {"op": "rotate", "deg": 90.0}
    assert d["parts"][1] == {"op": "move", "meters": 1.0, "node": "n23"}


def test_roundtrip_through_json():
    p = Program(program_id="t1", parts=[Part(op="move", meters=1.0, node="n23")])
    p2 = Program.model_validate_json(p.model_dump_json(by_alias=True, exclude_none=True))
    assert p2.route() == ["n23"]
    assert p2.dwell_part() is None


def test_route_and_dwell_part():
    p = Program(program_id="t", parts=[
        Part(op="rotate", deg=-90.0),
        Part(op="move", meters=1.0, node="a"),
        Part(op="move", meters=1.0, node="b"),
        Part(op="wait", seconds=1.5),
    ])
    assert p.route() == ["a", "b"]
    assert p.dwell_part().op == "wait"  # type: ignore[union-attr]


def test_empty_program_is_a_cancel():
    assert Program(program_id="").parts == []


def test_part_op_is_literal():
    with pytest.raises(Exception):
        Part(op="dance")


def test_state_roundtrip():
    st = State(serial_number="rob", program_id="t1", part_index=2, last_node_id="a",
               agv_position=AgvPosition(x=1.0, y=2.0, theta=0.5),
               driving=True, errors=[Error(error_type="wallCollision")])
    st2 = State.model_validate_json(st.model_dump_json(by_alias=True, exclude_none=True))
    assert st2.agv_position.x == 1.0
    wire = st.wire()
    assert "agvPosition" in wire and "partIndex" in wire and "lastNodeId" in wire


def test_state_carries_speech_bubble():
    st = State(serial_number="rob", saying="stuck here!")
    wire = st.wire()
    assert wire["saying"] == "stuck here!"
    assert State(serial_number="rob").wire().get("saying") is None  # no bubble
