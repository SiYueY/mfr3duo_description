cmake_minimum_required(VERSION 3.8)
project(mfr3duo_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config launch rviz mjcf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/view_model.py DESTINATION share/${PROJECT_NAME}/scripts)
install(FILES README.md LICENSE NOTICE ASSET_MANIFEST.json CHANGELOG.md pyproject.toml uv.lock .python-version CONTRIBUTING.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME asset_provenance
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/verify_assets.py"
      --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME asset_provenance_negative
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_asset_provenance.py"
      --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME urdf
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_urdf.py"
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
    foreach(suite equivalence mjcf_fixture sensors motion shared_grasp sv_authority sensor_contract)
      add_test(NAME native_${suite}
        COMMAND "${MFR3DUO_MJCF_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_${suite}.py"
          --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
    endforeach()
    set_tests_properties(native_sensors native_sensor_contract PROPERTIES
      ENVIRONMENT "MUJOCO_GL=osmesa;LIBGL_ALWAYS_SOFTWARE=1"
      TIMEOUT 180)
    set_tests_properties(native_mjcf_fixture PROPERTIES TIMEOUT 60)
    foreach(suite rmq_motion rmq_grip)
      add_test(NAME native_${suite}
        COMMAND "${MFR3DUO_MJCF_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_${suite}.py")
      set_tests_properties(native_${suite} PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" TIMEOUT 600)
    endforeach()
  endif()
endif()

ament_package()
