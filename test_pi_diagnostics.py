"""Offline checks; no network, model, serial, camera or movement required."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from hermes_plugin.pi_diagnostics import probe, discover, call_peer, peer_config, register
from agent_tool_roles import ROLES

class DiagnosticsTests(unittest.TestCase):
    def test_scope(self):
        tools = ROLES["systems_engineer"]
        self.assertEqual(sum(map(len, tools.values())), 8)
        self.assertNotIn("rover_control", tools)
        self.assertEqual(set(ROLES["vision_evidence"]["rover_control"]),
            {"platform_capture_image", "platform_get_depth", "platform_describe_image"})
    def test_no_arbitrary_command(self):
        with patch("hermes_plugin.pi_diagnostics.command") as run:
            self.assertIn("error", probe({"group": "host; reboot"}))
            self.assertIn("error", probe({"group": "host", "command": "reboot"}))
            run.assert_not_called()
            run.return_value = {"exit": 0}
            self.assertEqual(len(probe({"group": "ports"})["commands"]), 2)
            self.assertEqual(run.call_args_list[0].args[0], ["ss", "-lnt"])
    def test_snapshot_is_bounded(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict("os.environ", {
            "ROVER_PROJECT_DIR": tmp, "ROVER_RUNTIME_DIR": tmp}):
            (Path(tmp)/"mapping_status.json").write_text(json.dumps({
                 "tracking": True, "map_id": "warehouse", "secret": "private", "timestamp": 0}))
            r = probe({"group": "mapping"})
            self.assertEqual(r["snapshots"][0]["evidence"]["map_id"], "warehouse")
            self.assertNotIn("secret", r["snapshots"][0]["evidence"])
            self.assertFalse(r["snapshots"][0]["verified_by_probe"])
    def test_peer_file_private_and_discovery_no_secrets(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/"peers.json"
            p.write_text(json.dumps({"vision-evidence": {"port": 8649, "model": "vision-evidence", "key": "private"}}))
            with patch("hermes_plugin.pi_diagnostics.peer_file", return_value=p):
                p.chmod(0o644)
                self.assertFalse(peer_config()[0])
                p.chmod(0o600)
                self.assertEqual(discover({})["configured"], ["vision-evidence"])
                self.assertNotIn("private", json.dumps(discover({})))
    def test_calls_local_only_and_treats_results_as_reports(self):
        peer = {"vision-evidence": {"port": 8649, "model": "vision-evidence", "key": "private"}}
        with patch("hermes_plugin.pi_diagnostics.peer_config", return_value=(peer, None)), patch(
            "hermes_plugin.pi_diagnostics.http.client.HTTPConnection") as conn:
            self.assertIn("error", call_peer({"agent": "operator", "request": "move"}))
            conn.assert_not_called()
            reply = conn.return_value.getresponse.return_value
            reply.status = 200
            reply.read.return_value = b'{"choices":[{"message":{"content":"distance reported"}}]}'
            res = call_peer({"agent": "vision-evidence", "request": "measure depth"})
            conn.assert_called_once_with("127.0.0.1", 8649, timeout=60)
            self.assertEqual(res["reported_evidence"], "distance reported")
            self.assertFalse(res["independently_verified"])
            self.assertNotIn("private", json.dumps(res))
            self.assertEqual(conn.return_value.request.call_args.args[1], "/v1/chat/completions")
    def test_timeout_unknown_and_no_retry(self):
        peer = {"vision-evidence": {"port": 8649, "model": "vision-evidence", "key": "secret"}}
        with patch("hermes_plugin.pi_diagnostics.peer_config", return_value=(peer, None)), patch(
            "hermes_plugin.pi_diagnostics.http.client.HTTPConnection", side_effect=TimeoutError) as conn:
            r = call_peer({"agent": "vision-evidence", "request": "read depth"})
            conn.assert_called_once()
            self.assertIn("outcome unknown", r["error"])
    def test_register(self):
        ctx = Mock()
        register(ctx)
        self.assertEqual({c.kwargs["name"] for c in ctx.register_tool.call_args_list},
                         {"pi_probe", "agent_discover", "agent_call"})

if __name__ == "__main__":
    unittest.main()
