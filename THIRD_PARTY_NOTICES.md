# Third-party projects

- Hugging Face LeRobot: https://github.com/huggingface/lerobot — Apache-2.0; pinned source is fetched separately. The included compatibility patch modifies its motor bus module. Preserve upstream notices when distributing the source.
- ROS 2 / rosbridge_suite / web_video_server: separately installed dependencies; retain their respective licenses.
- Feetech SDK: separately installed via feetech-servo-sdk; consult that distribution's license.
- ROS-MCP: https://github.com/robotmcp/ros-mcp-server — separately installed client integration, not bundled.
- OrbbecSDK_ROS2 and Nav2: optional dependencies, not bundled.

The package metadata declares Apache-2.0. The repository owner should verify authorship and the intended license of contributed code before publication. Architecture exports contain no robot photographs. No credentials, robot calibration files or trained weights are intentionally distributed.
