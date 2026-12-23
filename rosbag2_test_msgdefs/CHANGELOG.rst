^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosbag2_test_msgdefs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.33.6 (2026-12-23)
-------------------
* Remove ADD_LINTER_TESTS from generated-code lint on interface packages (`#2539 <https://github.com/ros2/rosbag2/issues/2539>`_) (`#2624 <https://github.com/ros2/rosbag2/issues/2624>`_)
  rosidl_generate_interfaces(... ADD_LINTER_TESTS) makes the generator
  lint its own generated C/C++/Python message bindings (cpplint,
  cppcheck, uncrustify, mypy) as part of every colcon test run of this
  package. That check belongs to the generator test suite
  (ros2/rosidl rosidl_generator_tests), which exists to catch style
  regressions in the generator itself - it is not actionable from an
  interface package, since any failure here is a rosidl bug, not
  something this package can fix.
  On CI dashboards this shows up as a large, mostly-fixed chunk of test
  wall-clock time spent relinting generated code on every build,
  disproportionately so on Windows where each lint invocation is a
  separate subprocess spawn. See
  https://github.com/mjcarroll/ros-project-management/issues/19 for the
  measurements.
  (cherry picked from commit 910c07f37e483e16f94e593e0a1609919f718286)
* Contributors: Michael Carroll

0.33.5 (2026-12-07)
-------------------

0.33.4 (2026-09-08)
-------------------

0.33.3 (2026-05-12)
-------------------

0.33.2 (2026-04-30)
-------------------

0.33.1 (2026-04-14)
-------------------

* Support relative includes for IDL in local message definition (`#2241 <https://github.com/ros2/rosbag2/issues/2241>`_)
* Fix CMAKE deprecation (`#2067 <https://github.com/ros2/rosbag2/issues/2067>`_)
* Add support for searching message definitions in nested subdirectories (`#2055 <https://github.com/ros2/rosbag2/issues/2055>`_)

* Contributors: Hunter L. Allen, Michael Orlov, mosfet80

0.33.0 (2025-04-25)
-------------------

0.32.0 (2025-04-18)
-------------------
* Add support for finding action types message definitions in the `LocalMessageDefinitionSource`
  class to be able to store actions message definitions during recording. (`#1965 <https://github.com/ros2/rosbag2/issues/1965>`_)
* Contributors: Tomoya Fujita

0.31.0 (2025-02-02)
-------------------

0.30.0 (2024-11-26)
-------------------

0.29.0 (2024-09-03)
-------------------

0.28.0 (2024-06-17)
-------------------

0.27.0 (2024-04-30)
-------------------

0.26.1 (2024-04-17)
-------------------

0.26.0 (2024-04-16)
-------------------

0.25.0 (2024-03-27)
-------------------
* Implement service recording and display info about recorded services (`#1480 <https://github.com/ros2/rosbag2/issues/1480>`_)
* Contributors: Barry Xu

0.24.0 (2023-07-11)
-------------------
* Don't crash when type definition cannot be found (`#1350 <https://github.com/ros2/rosbag2/issues/1350>`_)
  * Don't fail when type definition cannot be found
* Contributors: Emerson Knapp

0.23.0 (2023-04-28)
-------------------

0.22.0 (2023-04-18)
-------------------

0.21.0 (2023-04-12)
-------------------
* rosbag2_cpp: move local message definition source out of MCAP plugin (`#1265 <https://github.com/ros2/rosbag2/issues/1265>`_)
  The intention of this PR is to move the message-definition-finding capability outside of rosbag2_storage_mcap, and allow any rosbag2 storage plugin to store message definitions.
* Contributors: james-rms
