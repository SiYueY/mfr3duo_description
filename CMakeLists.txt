cmake_minimum_required(VERSION 3.8)
project(mfr3duo_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config launch rviz mjcf examples
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE NOTICE ASSET_MANIFEST.json CHANGELOG.md pyproject.toml uv.lock .python-version CONTRIBUTING.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME asset_provenance
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/verify_assets.py"
      --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME description
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_description.py"
      --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME physics_contract
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_physics_contract.py"
      --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
  option(MFR3DUO_ENABLE_MJCF_TESTS "Run native MuJoCo 3.17.0 model tests" OFF)
  set(MFR3DUO_MJCF_PYTHON "${Python3_EXECUTABLE}" CACHE FILEPATH "Python interpreter with MuJoCo, NumPy and PyYAML")
  if(MFR3DUO_ENABLE_MJCF_TESTS)
    add_test(NAME native_mjcf
      COMMAND "${MFR3DUO_MJCF_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_mjcf.py"
        --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME native_grasp
      COMMAND "${MFR3DUO_MJCF_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_grasp.py"
        --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
    foreach(suite equivalence runtime sensor_runtime motion shared_grasp)
      add_test(NAME native_${suite}
        COMMAND "${MFR3DUO_MJCF_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_${suite}.py"
          --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
    endforeach()
    set_tests_properties(native_sensor_runtime PROPERTIES
      ENVIRONMENT "MUJOCO_GL=osmesa;LIBGL_ALWAYS_SOFTWARE=1"
      TIMEOUT 180)
    set_tests_properties(native_runtime PROPERTIES TIMEOUT 60)
  endif()
endif()

ament_package()
