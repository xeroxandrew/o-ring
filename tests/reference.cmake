cmake_minimum_required(VERSION 3.20)

# CTest runs this script in the build tree, never in the source tree.
string(RANDOM LENGTH 12 run_id)
set(work "${CMAKE_CURRENT_BINARY_DIR}/reference-${run_id}")

function(run_drop root name expected_code)
  execute_process(
    COMMAND "${PROGRAM}" --output-dir "${work}/${name}"
    WORKING_DIRECTORY "${root}"
    RESULT_VARIABLE code)
  if(NOT "${code}" STREQUAL "${expected_code}")
    message(FATAL_ERROR "${name} returned ${code}, expected ${expected_code}")
  endif()
endfunction()

run_drop("${ROOT}" original 0)
run_drop("${ROOT}" replay 0)
foreach(artifact IN ITEMS trajectory.csv summary.json)
  file(SHA256 "${work}/original/${artifact}" original)
  file(SHA256 "${work}/replay/${artifact}" replay)
  if(NOT original STREQUAL replay)
    message(FATAL_ERROR "Non-reproducible ${artifact}")
  endif()
endforeach()

file(READ "${work}/original/summary.json" result)
foreach(field IN ITEMS passed steps timestep_s initial_height_m sphere_radius_m gravity_m_s2
                       first_contact_s max_freefall_error_m)
  string(JSON ${field} GET "${result}" ${field})
endforeach()
if(NOT passed OR NOT steps EQUAL 5000 OR NOT timestep_s EQUAL 0.0001
   OR NOT initial_height_m EQUAL 0.06 OR NOT sphere_radius_m EQUAL 0.01
   OR NOT gravity_m_s2 EQUAL 9.81)
  message(FATAL_ERROR "Regression fixture or parameters changed")
endif()

# For z[n] = z[0] - g*dt^2*n*(n+1)/2, n=1010 first crosses the plane.
# The preceding sample (n=1009) has the largest pre-contact height error.
if(first_contact_s LESS 0.10099999 OR first_contact_s GREATER 0.10100001
   OR max_freefall_error_m LESS 0.00004949 OR max_freefall_error_m GREATER 0.00004950)
  message(FATAL_ERROR "Free fall or contact timing diverged from the Euler solution")
endif()
file(STRINGS "${work}/original/trajectory.csv" rows)
list(LENGTH rows count)
list(GET rows 0 header)
if(NOT count EQUAL 5002 OR NOT header STREQUAL "time_s,height_m,velocity_m_s,contact_count")
  message(FATAL_ERROR "Expected the header and all 5001 simulation states")
endif()

# A trajectory through a disabled floor must be recorded as a failed experiment.
set(fixture "models/fixtures/reference.xml")
file(READ "${ROOT}/${fixture}" xml)
string(REPLACE "name=\"floor\"" "name=\"floor\" contype=\"0\" conaffinity=\"0\"" xml "${xml}")
file(MAKE_DIRECTORY "${work}/invalid/models/fixtures")
file(WRITE "${work}/invalid/${fixture}" "${xml}")
run_drop("${work}/invalid" disabled_floor 1)
file(READ "${work}/disabled_floor/summary.json" result)
string(JSON passed GET "${result}" passed)
string(JSON contact GET "${result}" first_contact_s)
if(passed OR NOT contact EQUAL -1)
  message(FATAL_ERROR "Disabled floor was reported as a valid contact")
endif()
