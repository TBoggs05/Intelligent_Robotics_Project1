import importlib.util
import json
from pathlib import Path
import sys
from threading import Event, Thread
import time
from types import ModuleType
from unittest.mock import Mock

import pytest
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String


def load_nlp_main(monkeypatch):
    for module_name, attribute in (
        ('nlp_pckg.retrieval', 'SemanticRetriever'),
        ('nlp_pckg.construct_prompt', 'build_prompt'),
        ('nlp_pckg.llama_interface', 'generate_response'),
        ('nlp_pckg.command_router', 'CommandRouter'),
    ):
        module = ModuleType(module_name)
        setattr(module, attribute, Mock())
        monkeypatch.setitem(sys.modules, module_name, module)
    path = Path(__file__).parents[1] / 'nlp_pckg' / 'main.py'
    spec = importlib.util.spec_from_file_location('nlp_main_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def nlp_node(monkeypatch):
    module = load_nlp_main(monkeypatch)
    monkeypatch.setattr(Node, '__init__', lambda self, name: None)
    publisher = Mock()
    create_publisher = Mock(return_value=publisher)
    monkeypatch.setattr(Node, 'create_publisher', create_publisher)
    monkeypatch.setattr(Node, 'create_subscription', Mock())
    monkeypatch.setattr(Node, 'get_logger', Mock(return_value=Mock()))
    node = module.RAGNode()
    publisher.get_subscription_count.return_value = 1
    node.status_subscriber.get_publisher_count.return_value = 1
    create_publisher.assert_called_once_with(String, '/tour/command', 10)
    return node, publisher


@pytest.mark.parametrize(('intent', 'command'), [
    ('start_tour', 'give tour'),
    ('continue_tour', 'continue tour'),
    ('navigate_bathroom', 'go Bathroom'),
    ('navigate_library', 'go Youngblood_Energy_Library'),
    ('navigate_lounge', 'go ConocoPhilips_Student_Lounge'),
    ('navigate_hougen', 'go Dr_Hougens_office'),
    ('stop', 'cancel'),
])
def test_publish_tour_command(nlp_node, intent, command):
    node, publisher = nlp_node
    request_id = node.publish_command(intent)
    assert json.loads(publisher.publish.call_args.args[0].data) == {
        'command': command, 'request_id': request_id,
    }


def test_unknown_intent_is_not_published(nlp_node):
    node, publisher = nlp_node
    node.publish_command('unknown')
    publisher.publish.assert_not_called()


def test_tour_command_waits_for_discovery(nlp_node, monkeypatch):
    node, publisher = nlp_node
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    publisher.get_subscription_count.side_effect = [0, 1, 1]
    assert node.publish_command('start_tour', discovery_timeout=1.0)
    publisher.publish.assert_called_once()


def test_tour_command_is_not_sent_without_coordinator(nlp_node, capsys):
    node, publisher = nlp_node
    publisher.get_subscription_count.return_value = 0
    assert node.publish_command('start_tour', discovery_timeout=0) is None
    publisher.publish.assert_not_called()
    assert 'command was not sent' in capsys.readouterr().out


def test_stop_does_not_wait_for_status_discovery(nlp_node):
    node, publisher = nlp_node
    node.status_subscriber.get_publisher_count.return_value = 0
    assert node.publish_command('stop', discovery_timeout=0)
    assert json.loads(publisher.publish.call_args.args[0].data)['command'] == 'cancel'


def test_tour_examples_include_reported_phrases_and_negations():
    path = Path(__file__).parents[1] / 'nlp_pckg' / 'commands.json'
    entries = json.loads(path.read_text(encoding='utf-8'))
    examples = {entry['id']: set(entry['examples']) for entry in entries}
    assert 'start a tour' in examples['start_tour']
    assert 'lets continue' in examples['continue_tour']
    assert {'do not start a tour', "don't start a tour", 'do not continue',
            "don't continue", "let's not continue"} <= examples['negated_request']


@pytest.mark.parametrize('phrase', [
    "don't give me a tour",
    'please do not continue the tour',
    'never start a tour',
    'DON\u2019T START A TOUR',
])
def test_explicit_negation_never_becomes_a_navigation_command(monkeypatch, phrase):
    sentence_transformers = ModuleType('sentence_transformers')
    sentence_transformers.SentenceTransformer = Mock()
    monkeypatch.setitem(sys.modules, 'sentence_transformers', sentence_transformers)
    path = Path(__file__).parents[1] / 'nlp_pckg' / 'command_router.py'
    spec = importlib.util.spec_from_file_location('command_router_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    router = module.CommandRouter.__new__(module.CommandRouter)
    router.model = Mock()
    router.model.encode.return_value = np.array([1.0])
    router.embeddings = np.array([[1.0]])
    router.command_ids = ['start_tour']
    router.examples = ['start a tour']
    assert router.match_command(phrase)[0]['command'] == 'negated_request'
    assert router.match_command('start a tour')[0]['command'] == 'start_tour'


def test_tour_status_reports_destination_and_ignores_old_request(nlp_node, monkeypatch, capsys):
    node, _ = nlp_node
    request_id = node.publish_command('start_tour')
    node.status_callback(String(data=json.dumps({
        'request_id': 'old', 'state': 'navigating', 'destination': 'Bathroom',
    })))
    assert node.command_status is None
    node.status_callback(String(data=json.dumps({
        'request_id': request_id, 'state': 'navigating', 'destination': 'Youngblood_Energy_Library',
        'error': None,
    })))
    node.wait_for_command_status('start_tour')
    assert 'Closest POI is: Youngblood_Energy_Library' in capsys.readouterr().out


def test_tour_status_reports_coordinator_error(nlp_node, capsys):
    node, _ = nlp_node
    request_id = node.publish_command('start_tour')
    node.status_callback(String(data=json.dumps({
        'request_id': request_id, 'error': 'Localization transform is stale or clocks disagree.',
    })))
    node.wait_for_command_status('start_tour')
    assert 'Error: Localization transform is stale' in capsys.readouterr().out


def test_tour_status_timeout_warns_before_retry(nlp_node, capsys):
    node, _ = nlp_node
    node.status_callback(String(data=json.dumps({'request_id': None, 'error': 'old'})))
    assert node.command_status is None
    node.publish_command('start_tour')
    node.wait_for_command_status('start_tour', timeout=0)
    assert 'Check pjstatus before retrying' in capsys.readouterr().out


@pytest.mark.parametrize('state', ['arrived', 'tour_complete'])
@pytest.mark.parametrize(('destination', 'name'), [
    ('Bathroom', 'Bathroom'),
    ('Youngblood_Energy_Library', 'Youngblood Energy Library'),
    ('ConocoPhilips_Student_Lounge', 'ConocoPhilips Student Lounge'),
    ('Dr_Hougens_office', "Dr. Hougen's office"),
])
def test_arrival_announced_once_after_command_response(nlp_node, capsys, destination, name, state):
    node, _ = nlp_node
    request_id = node.publish_command('start_tour')
    node.status_callback(String(data=json.dumps({
        'request_id': request_id, 'state': 'navigating', 'destination': destination,
        'error': None,
    })))
    node.wait_for_command_status('start_tour')
    capsys.readouterr()
    arrival = String(data=json.dumps({
        'request_id': request_id, 'state': state, 'destination': destination,
        'error': None,
    }))
    node.status_callback(arrival)
    node.status_callback(arrival)
    assert capsys.readouterr().out == f'Arrived at {name}\n'
    node.status_callback.__globals__['generate_response'].assert_not_called()


def test_arrival_ignores_other_requests_and_errors(nlp_node, capsys):
    node, _ = nlp_node
    request_id = node.publish_command('continue_tour')
    node.status_callback(String(data=json.dumps({
        'request_id': 'other', 'state': 'arrived', 'destination': 'Bathroom', 'error': None,
    })))
    node.status_callback(String(data=json.dumps({
        'request_id': [], 'state': 'arrived', 'destination': 'Bathroom', 'error': None,
    })))
    node.status_callback(String(data=json.dumps({
        'request_id': request_id, 'state': 'arrived', 'destination': 'Bathroom', 'error': 'busy',
    })))
    assert capsys.readouterr().out == ''


def test_arrival_is_processed_while_main_thread_waits(monkeypatch, capsys):
    monkeypatch.setenv('ROS_DOMAIN_ID', '222')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    module = load_nlp_main(monkeypatch)
    rclpy.init()
    node = module.RAGNode()
    coordinator = Node('mock_tour_status')
    publisher = coordinator.create_publisher(String, '/tour/status', 10)
    coordinator.create_subscription(String, '/tour/command', lambda message: None, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    arrival_printed = Event()
    original_print = print

    def observe_print(*args, **kwargs):
        original_print(*args, **kwargs)
        if args and args[0] == 'Arrived at Bathroom':
            arrival_printed.set()

    monkeypatch.setattr('builtins.print', observe_print)
    try:
        deadline = time.monotonic() + 10
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(coordinator, timeout_sec=0.1)
        assert publisher.get_subscription_count() > 0
        request_id = node.publish_command('start_tour')
        publisher.publish(String(data=json.dumps({
            'request_id': request_id, 'state': 'navigating',
            'destination': 'Bathroom', 'error': None,
        })))
        node.wait_for_command_status('start_tour')
        publisher.publish(String(data=json.dumps({
            'request_id': request_id, 'state': 'arrived',
            'destination': 'Bathroom', 'error': None,
        })))
        assert arrival_printed.wait(5)
        assert 'Arrived at Bathroom' in capsys.readouterr().out
    finally:
        executor.shutdown()
        spin_thread.join()
        node.destroy_node()
        coordinator.destroy_node()
        rclpy.try_shutdown()