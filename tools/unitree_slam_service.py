#!/usr/bin/env python3
"""Start or stop the G1 unitree_slam service via RobotStateClient.

`start` also starts lidar_driver. Relocation fails with error 501
("Lack of lidar or imu data") when that service is stopped.

Docs: https://support.unitree.com/home/zh/G1_developer/robot_state_client_interface
The G1 device-state API is the B2 RobotStateClient.

    ServiceSwitch(name, swit)
        swit 1 = start, 0 = stop
        return 0 on success
        5201 service switch failed
        5202 service is protected

ServiceSwitch status: 0 = running, 1 = stopped.
ServiceList uses the same codes, but it can lag behind the real process.
The slam_operate RPC is the live check: it answers while the service is up
and times out (3104) after the service is stopped.

Usage:
    python3 unitree_slam_service.py status
    python3 unitree_slam_service.py start
    python3 unitree_slam_service.py stop
    python3 unitree_slam_service.py test
"""

from __future__ import annotations

import argparse
import json
import sys
import time

from unitree_sdk2py.b2.robot_state.robot_state_api import (
    ROBOT_STATE_API_ID_SERVICE_LIST,
    ROBOT_STATE_API_ID_SERVICE_SWITCH,
    ROBOT_STATE_API_VERSION,
    ROBOT_STATE_ERR_SERVICE_PROTECTED,
    ROBOT_STATE_ERR_SERVICE_SWITCH,
    ROBOT_STATE_SERVICE_NAME,
)
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.rpc.client import Client
from unitree_sdk2py.rpc.internal import RPC_ERR_CLIENT_API_TIMEOUT

SERVICE_NAME = "unitree_slam"
LIDAR_SERVICE_NAME = "lidar_driver"
SLAM_RPC_NAME = "slam_operate"
NETWORK_INTERFACE = "eth0"
DOMAIN_ID = 0
TIMEOUT_SEC = 10.0
SLAM_PROBE_TIMEOUT_SEC = 2.0

# ServiceList / ServiceSwitch status field.
STATUS_RUNNING = 0
STATUS_STOPPED = 1
STATUS_LABEL = {STATUS_RUNNING: "running", STATUS_STOPPED: "stopped"}


def status_label(status: int) -> str:
    return STATUS_LABEL.get(status, f"unknown({status})")


class ServiceState:
    def __init__(self, name: str, status: int, protect):
        self.name = name
        self.status = status
        self.protect = protect


class RobotStateClient(Client):
    """B2/G1 robot_state client. The packaged RobotStateClient imports a
    missing client_internal module, so the same RPC calls live here."""

    def __init__(self) -> None:
        super().__init__(ROBOT_STATE_SERVICE_NAME, False)
        self._SetApiVerson(ROBOT_STATE_API_VERSION)
        self._RegistApi(ROBOT_STATE_API_ID_SERVICE_SWITCH, 0)
        self._RegistApi(ROBOT_STATE_API_ID_SERVICE_LIST, 0)

    def service_list(self):
        code, data = self._Call(ROBOT_STATE_API_ID_SERVICE_LIST, "{}")
        if code != 0:
            return code, None
        services = []
        for item in json.loads(data):
            services.append(
                ServiceState(item["name"], item["status"], item["protect"])
            )
        return code, services

    def service_switch(self, name: str, enable: bool):
        parameter = json.dumps({"name": name, "switch": int(enable)})
        code, data = self._Call(ROBOT_STATE_API_ID_SERVICE_SWITCH, parameter)
        if code != 0:
            return code, None
        status = json.loads(data)["status"]
        if status == 5:
            return ROBOT_STATE_ERR_SERVICE_PROTECTED, status
        if status not in (STATUS_RUNNING, STATUS_STOPPED):
            return ROBOT_STATE_ERR_SERVICE_SWITCH, status
        return code, status


def connect() -> RobotStateClient:
    ChannelFactoryInitialize(DOMAIN_ID, NETWORK_INTERFACE)
    client = RobotStateClient()
    client.SetTimeout(TIMEOUT_SEC)
    return client


def find_service(client: RobotStateClient, name: str):
    code, services = client.service_list()
    if code != 0:
        raise RuntimeError(f"ServiceList failed, code={code}")
    for service in services:
        if service.name == name:
            return service
    names = ", ".join(service.name for service in services)
    raise RuntimeError(f"service {name!r} not in ServiceList: {names}")


def print_service(prefix: str, service) -> None:
    print(
        f"{prefix}{service.name}: status={service.status} "
        f"({status_label(service.status)}), protect={service.protect}"
    )


def switch(client: RobotStateClient, name: str, enable: bool) -> int:
    action = "start" if enable else "stop"
    code, status = client.service_switch(name, enable)
    if code != 0:
        raise RuntimeError(f"{action} {name} failed, code={code}, status={status}")
    print(
        f"ServiceSwitch({name}, {int(enable)}) ok, "
        f"code={code}, status={status} ({status_label(status)})"
    )
    return status


def start_service(client: RobotStateClient, name: str) -> None:
    status = switch(client, name, True)
    if status != STATUS_RUNNING:
        raise RuntimeError(f"{name} expected running ({STATUS_RUNNING}), got status={status}")


def slam_rpc_alive() -> tuple:
    """Return (alive, detail) for the slam_operate RPC service."""
    probe = Client(SLAM_RPC_NAME, False)
    probe.SetTimeout(SLAM_PROBE_TIMEOUT_SEC)
    code, data = probe.GetServerApiVersion()
    if code == 0:
        return True, data
    if code == RPC_ERR_CLIENT_API_TIMEOUT:
        return False, f"timeout code={code}"
    return False, f"code={code} data={data}"


def print_slam_rpc(prefix: str) -> bool:
    alive, detail = slam_rpc_alive()
    state = "reachable" if alive else "unreachable"
    print(f"{prefix}{SLAM_RPC_NAME} {state}: {detail}")
    return alive


def wait_slam_rpc(expect_alive: bool, timeout_sec: float) -> bool:
    """Poll slam_operate until it matches expect_alive or timeout_sec elapses."""
    deadline = time.time() + timeout_sec
    while True:
        alive = print_slam_rpc("")
        if alive == expect_alive:
            return True
        if time.time() >= deadline:
            return False
        time.sleep(0.5)


def cmd_status(client: RobotStateClient) -> int:
    print_service("ServiceList ", find_service(client, LIDAR_SERVICE_NAME))
    print_service("ServiceList ", find_service(client, SERVICE_NAME))
    print_slam_rpc("")
    return 0


def cmd_start(client: RobotStateClient) -> int:
    start_service(client, LIDAR_SERVICE_NAME)
    start_service(client, SERVICE_NAME)
    if not wait_slam_rpc(True, 10.0):
        raise RuntimeError(f"{SLAM_RPC_NAME} did not come back after start")
    return cmd_status(client)


def cmd_stop(client: RobotStateClient) -> int:
    status = switch(client, SERVICE_NAME, False)
    if status != STATUS_STOPPED:
        raise RuntimeError(f"expected stopped ({STATUS_STOPPED}), got status={status}")
    if not wait_slam_rpc(False, 8.0):
        raise RuntimeError(f"{SLAM_RPC_NAME} still reachable after stop")
    return cmd_status(client)


def cmd_test(client: RobotStateClient) -> int:
    """Stop, confirm the RPC is gone, start, confirm it is back."""
    original = find_service(client, SERVICE_NAME)
    print_service("before: ", original)
    original_running = print_slam_rpc("before: ")

    print("--- stop ---")
    status = switch(client, SERVICE_NAME, False)
    if status != STATUS_STOPPED:
        raise RuntimeError(f"stop status={status}, expected {STATUS_STOPPED}")
    if not wait_slam_rpc(False, 8.0):
        raise RuntimeError(f"{SLAM_RPC_NAME} still reachable after stop")
    print_service("ServiceList after stop: ", find_service(client, SERVICE_NAME))

    print("--- start ---")
    start_service(client, LIDAR_SERVICE_NAME)
    status = switch(client, SERVICE_NAME, True)
    if status != STATUS_RUNNING:
        raise RuntimeError(f"start status={status}, expected {STATUS_RUNNING}")
    if not wait_slam_rpc(True, 10.0):
        raise RuntimeError(f"{SLAM_RPC_NAME} did not come back after start")
    print_service("ServiceList after start: ", find_service(client, SERVICE_NAME))

    if not original_running:
        print("--- restore original stopped state ---")
        switch(client, SERVICE_NAME, False)
        time.sleep(0.5)
        print_slam_rpc("restored: ")

    print("test passed")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Control the unitree_slam service")
    parser.add_argument(
        "command",
        choices=("status", "start", "stop", "test"),
        help="status: query; start/stop: switch; test: stop then start and check",
    )
    args = parser.parse_args()

    client = connect()
    commands = {
        "status": cmd_status,
        "start": cmd_start,
        "stop": cmd_stop,
        "test": cmd_test,
    }
    try:
        return commands[args.command](client)
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
