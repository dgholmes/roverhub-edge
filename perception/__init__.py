"""RoverHub perception: on-device detection beside robot_bridge.

Design: docs/superpowers/specs/2026-10-26-ai-detection-module-design.md (root
repo). This package never imports robot_bridge or the Dobot SDK
(tests/test_isolation.py enforces it); it reads the camera stream and talks to
the cloud over MQTT/HTTP like any other client.
"""
