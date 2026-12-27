#!/usr/bin/env python3
"""
ROS Topic Discovery Tool for PIB Robot.

Lists all available ROS topics and their message types from the robot's
rosbridge server. Useful for debugging and exploring available data streams.

Usage:
    python -m pib3.tools.list_topics --host 172.26.34.149

    # Filter topics by name pattern:
    python -m pib3.tools.list_topics --host 172.26.34.149 --filter camera

    # Show only specific message types:
    python -m pib3.tools.list_topics --host 172.26.34.149 --type sensor_msgs
"""

import argparse
import sys
from typing import List, Optional, Tuple

from ..backends.rosbridge import RosConnection, ServiceError
from ..config import default_host


def list_topics(host: str, port: int = 9090, filter_pattern: Optional[str] = None,
                type_filter: Optional[str] = None) -> List[Tuple[str, str]]:
    """
    Connect to the robot and print all ROS topics with their types.

    Args:
        host: Robot IP address.
        port: Rosbridge websocket port.
        filter_pattern: Optional pattern to filter topic names (case-insensitive).
        type_filter: Optional pattern to filter message types (case-insensitive).

    Returns:
        ``(topic, type)`` pairs, sorted by name.

    Raises:
        ConnectionError: if the robot cannot be reached.
        ServiceError: if it does not tell its topics.
    """
    print(f"Connecting to {host}:{port}...")
    ros = RosConnection(host, port)
    ros.open(timeout=10.0)
    try:
        print("Connected!\n")
        reply = ros.call("/rosapi/topics", timeout=10.0)
    finally:
        ros.close()

    topics = sorted(zip(reply.get("topics", []), reply.get("types", [])))
    if filter_pattern:
        topics = [(t, ty) for t, ty in topics if filter_pattern.lower() in t.lower()]
    if type_filter:
        topics = [(t, ty) for t, ty in topics if type_filter.lower() in ty.lower()]
    if not topics:
        print("No topics found matching the filter criteria.")
        return topics

    # Calculate column width for alignment
    col_width = min(max(len(t) for t, _ in topics) + 2, 50)
    print(f"{'TOPIC':<{col_width}} MESSAGE TYPE")
    print("-" * (col_width + 40))
    for topic, topic_type in topics:
        print(f"{topic:<{col_width}} {topic_type}")
    print(f"\nTotal: {len(topics)} topic(s)")
    return topics


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="List ROS topics from PIB robot's rosbridge server.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # List all topics
  python -m pib3.tools.list_topics --host 172.26.34.149

  # Filter topics containing 'camera'
  python -m pib3.tools.list_topics --host 172.26.34.149 --filter camera

  # Show only sensor_msgs types
  python -m pib3.tools.list_topics --host 172.26.34.149 --type sensor_msgs

  # Combine filters
  python -m pib3.tools.list_topics --host 172.26.34.149 --filter imu --type sensor

Common topics on PIB robot:
  /camera_topic            - Camera stream, base64 JPEG (std_msgs/msg/String)
  /detections/<model>      - AI results of one model (datatypes/msg/DetectionArray)
  /models_status           - State of the AI models (datatypes/msg/ModelStatusArray)
  /joint_trajectory        - Motor positions (trajectory_msgs/msg/JointTrajectory)
  /imu                     - IMU sensor data (sensor_msgs/msg/Imu)
        """,
    )

    parser.add_argument(
        "--host",
        default=default_host(),
        help="Robot IP address (default: PIB3_HOST, here %(default)s)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=9090,
        help="Rosbridge port (default: 9090)",
    )
    parser.add_argument(
        "--filter", "-f",
        dest="filter_pattern",
        help="Filter topics by name (case-insensitive)",
    )
    parser.add_argument(
        "--type", "-t",
        dest="type_filter",
        help="Filter by message type (case-insensitive)",
    )

    args = parser.parse_args(argv)
    try:
        list_topics(
            host=args.host,
            port=args.port,
            filter_pattern=args.filter_pattern,
            type_filter=args.type_filter,
        )
    except (ConnectionError, ServiceError) as exc:
        print(f"Error: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""
TOPIC                         MESSAGE TYPE
---------------------------------------------------------------------
/audio_stream                 std_msgs/msg/Int16MultiArray
/camera_topic                 std_msgs/msg/String
/chat_is_listening            datatypes/msg/ChatIsListening
/chat_messages                datatypes/msg/ChatMessage
/client_count                 std_msgs/msg/Int32
/connected_clients            rosbridge_msgs/msg/ConnectedClients
/delete_token                 std_msgs/msg/Empty
/display_image                datatypes/msg/DisplayImage
/doa_angle                    std_msgs/msg/Int32
/joint_trajectory             trajectory_msgs/msg/JointTrajectory
/motor_current                diagnostic_msgs/msg/DiagnosticStatus
/motor_settings               datatypes/msg/MotorSettings
/parameter_events             rcl_interfaces/msg/ParameterEvent
/program_input                datatypes/msg/ProgramInput
/proxy_run_program_feedback   datatypes/msg/ProxyRunProgramFeedback
/proxy_run_program_result     datatypes/msg/ProxyRunProgramResult
/proxy_run_program_status     datatypes/msg/ProxyRunProgramStatus
/public_api_token             std_msgs/msg/String
/quality_factor_topic         std_msgs/msg/Int32
/rosout                       rcl_interfaces/msg/Log
/size_topic                   std_msgs/msg/Int32MultiArray
/solid_state_relay_state      datatypes/msg/SolidStateRelayState
/timer_period_topic           std_msgs/msg/Float64
/voice_assistant_state        datatypes/msg/VoiceAssistantState
"""
