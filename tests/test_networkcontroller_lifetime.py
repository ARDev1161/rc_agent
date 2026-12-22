"""Regression: the gRPC server of NetworkController has a safe lifetime.

runServer builds the server synchronously (BuildAndStart does not block), so
its address_mask argument is used while it is alive, and a failed start is
reported without dereferencing a null server. The server is kept in server_
and shut down by shutdown() (called by the destructor) before the registered
service is destroyed. Earlier versions ran a detached thread that captured
its arguments and never stopped. This is a source-level lifetime guard;
ROS2 Humble CI compiles the source.
"""
from pathlib import Path
import re
import unittest

SOURCE = Path(__file__).resolve().parents[1] / "network" / "networkcontroller.cpp"


def method(source, signature):
    start = source.index(signature)
    end = source.index("\n}\n", start)
    return source[start:end]


class NetworkControllerLifetimeTest(unittest.TestCase):
    def test_failed_server_start_never_dereferences_null(self):
        body = method(SOURCE.read_text(), "int NetworkController::runServer(")
        build = body.index("server_ = builder.BuildAndStart()")
        guard = body.index("if (!server_)", build)
        stop = body.index("return -1;", guard)
        self.assertLess(build, guard)
        self.assertLess(guard, stop)
        self.assertIn("Failed to start gRPC server", body[guard:stop])

    def test_server_is_owned_not_detached(self):
        body = method(SOURCE.read_text(), "int NetworkController::runServer(")
        self.assertIn("builder.AddListeningPort(address_mask", body)
        self.assertNotIn(".detach()", body)
        self.assertNotRegex(body, r"std::thread")

    def test_shutdown_stops_server_and_joins_streams(self):
        body = method(SOURCE.read_text(), "void NetworkController::shutdown()")
        stop_stream = body.index("stopStream()")
        self.assertLess(stop_stream, body.index("stopArpingService()"))
        self.assertIn("thread.join()", body)
        self.assertIn("server_->Shutdown(", body)


if __name__ == "__main__":
    unittest.main()
