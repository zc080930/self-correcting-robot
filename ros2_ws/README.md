# ros2_ws/

ROS 2 packaging: the same logic, split into communicating processes.

| Belongs here | Does not belong |
|---|---|
| package sources, message definitions, launch files, parameter YAML | duplicated copies of logic that already exists elsewhere |

The rule is re-export, not re-implement: a node wraps a module, it does not
reimplement it.

**Stage:** 8.
