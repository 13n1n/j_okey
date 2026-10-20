import pytest

from sim.vda5050 import Action, ActionParameter, AgvPosition, Order, OrderNode, State


def make_order(**over):
    kw = dict(
        order_id="t1",
        serial_number="rob",
        nodes=[
            OrderNode(node_id="a", sequence_id=0),
            OrderNode(node_id="b", sequence_id=1,
                      actions=[Action(action_id="x1", action_type="wait",
                                      action_parameters=[ActionParameter(key="duration", value=2.0)])]),
        ],
        edges=[],
    )
    kw.update(over)
    return Order(**kw)


def test_camel_case_wire_format():
    o = make_order()
    d = o.wire()
    assert "orderId" in d and "serialNumber" in d and "nodes" in d
    node = d["nodes"][1]
    assert node["nodeId"] == "b" and node["sequenceId"] == 1
    assert node["actions"][0]["actionParameters"][0]["key"] == "duration"


def test_roundtrip_through_json():
    o = make_order()
    o2 = Order.model_validate_json(o.model_dump_json(by_alias=True, exclude_none=True))
    assert o2.route() == ["a", "b"]
    assert o2.action_nodes() == ["b"]


def test_state_roundtrip():
    st = State(serial_number="rob", order_id="t1", last_node_id="a",
               agv_position=AgvPosition(x=1.0, y=2.0, theta=0.5), driving=True)
    st2 = State.model_validate_json(st.model_dump_json(by_alias=True, exclude_none=True))
    assert st2.agv_position.x == 1.0
    assert st2.driving is True
    assert "agvPosition" in st.wire()


def test_route_and_action_nodes():
    o = make_order()
    assert o.route() == ["a", "b"]
    assert o.action_nodes() == ["b"]


def test_malformed_order_rejected():
    with pytest.raises(Exception):
        Order.model_validate({"nodes": "not-a-list"})
