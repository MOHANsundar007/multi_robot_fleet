"""Tests for the dashboard JSON payloads."""

import base64
import os

import pytest

from fleet_dashboard.dashboard_server import layout_payload, map_payload

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
MAP = os.path.join(SRC, 'fleet_navigation', 'maps', 'warehouse.yaml')
LAYOUT = os.path.join(SRC, 'fleet_gazebo', 'config', 'warehouse_layout.yaml')


@pytest.mark.skipif(not os.path.isfile(MAP), reason='map not in this checkout')
def test_map_payload_matches_header():
    payload = map_payload(MAP)
    assert len(base64.b64decode(payload['pixels'])) == payload['width'] * payload['height']
    assert payload['resolution'] == pytest.approx(0.05)


@pytest.mark.skipif(not os.path.isfile(LAYOUT), reason='layout not in this checkout')
def test_layout_payload():
    payload = layout_payload(LAYOUT)
    assert len(payload['stations']['pickup']) == 6
    assert len(payload['stations']['drop']) == 4
    assert len(payload['stations']['charging']) == 3
