"""Wire-level transport tests: resubscribe-on-reconnect (the fix that keeps
a flapped dispatcher from going permanently deaf) and the QoS 0 say wire."""
from unittest.mock import Mock

from lib.rpc import Say
from server.robot import Robot
import server.transport as transport


def make_robot(serial: str, client) -> Robot:
    return Robot(serial, "n22", 2.5, 2.5, client, lambda *a: None)


def test_open_wires_resubscribed_on_reconnect():
    client = Mock()
    r1 = make_robot("r1", client)
    make_robot("r2", client)
    assert client.subscribe.call_count == 2  # initial subscriptions
    transport._resubscribe(client)  # what on_connect fires after a flap
    topics = [c.args[0] for c in client.subscribe.call_args_list]
    assert topics.count("uagv/r1/state") == 2  # re-subscribed
    assert topics.count("uagv/r2/state") == 2
    r1.close()
    transport._resubscribe(client)
    topics = [c.args[0] for c in client.subscribe.call_args_list]
    assert topics.count("uagv/r1/state") == 2  # closed wire stays closed
    assert topics.count("uagv/r2/state") == 3


def test_publish_say_rides_qos0():
    client = Mock()
    robot = make_robot("r1", client)
    robot.publish_say(Say(text="hello"))
    client.publish.assert_called_once_with(
        "uagv/r1/say", '{"text":"hello"}', qos=0)
