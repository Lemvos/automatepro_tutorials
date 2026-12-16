^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for automatepro_tutorials
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (2026-12-15)
------------------
* Move both packages to ROS 2 Jazzy on Ubuntu 24.04. Version 1.1.1, kept on the branch humble, is the last one for ROS 2 Humble. The executables, topics, messages, and QoS settings of the examples are unchanged
* Name one service per sensor in the README instead of automatepro-core-driver.service: automatepro-imu.service, automatepro-gnss-position.service, and automatepro-gnss-heading.service
* Ask for ROS_PYTHON_CHECK_FIELDS=1 in the README for the Python examples: without it, ROS 2 Jazzy does not check the values in Python messages and sends a duty cycle of 300 as 44
* Install python3-can and python3-serial with apt for the CAN and RS485 examples, because Ubuntu 24.04 does not let pip install into the system Python

1.1.1 (2026-12-01)
------------------
* Name the AutomatePro software 3.0 paths in the READMEs: the ROS domain in /etc/opt/automatepro/automatepro.conf, its docs section, and automatepro-can0.service

1.1.0 (2026-09-22)
------------------
* Implement gnss_heading_node: prints the heading clockwise from north with its accuracy, or reports an invalid heading
* Switch the output off when digital_out_node, digital_drive_out_node, or warning_system_out_node stops on Ctrl+C or SIGTERM, and warn when no IO controller subscribes
* Print imu_node and analog_in_node data at most once per second
* Stop every example cleanly on Ctrl+C
* Drop the unused std_srvs, std_msgs, geometry_msgs, and ublox_msgs dependencies
* Run the ament linters, including the copyright check, on all sources

1.0.0 (2025-07-02)
------------------
* Initial release
