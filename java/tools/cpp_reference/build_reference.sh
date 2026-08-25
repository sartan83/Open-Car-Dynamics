#!/usr/bin/env bash
# Builds the C++ reference harness against the existing OCD library and, unless --timing is passed,
# regenerates the trace used by the Java parity test.
#
#   ./build_reference.sh            # regenerate ocd-models/src/test/resources/cpp_reference_trace.csv
#   ./build_reference.sh --timing   # print the per-step latency statistics of the C++ implementation
#
# The OCD C++ library has to be built first, see cmake_build/.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
build_dir="${repo_root}/cmake_build/build"
binary="${build_dir}/ocd_reference_trace"

if [[ ! -d "${build_dir}" ]]; then
  echo "missing ${build_dir}; build the C++ library first (see cmake_build/)" >&2
  exit 1
fi

includes=()
for dir in "${repo_root}"/lib/*/include; do
  includes+=("-I${dir}")
done
for dir in \
  "${repo_root}/submodules/tam__common/tum_helpers_cpp/include" \
  "${repo_root}/submodules/tam__common/tum_types_cpp/include" \
  "${repo_root}/submodules/tam__common/submodules/parameter_management/param_management_cpp/include" \
  "${repo_root}/submodules/tam__common/submodules/time_series_logging/tsl_logger_cpp/include"; do
  includes+=("-I${dir}")
done

g++ -std=c++20 -O3 -DNDEBUG \
  "${includes[@]}" \
  $(pkg-config --cflags eigen3) \
  "${repo_root}/java/tools/cpp_reference/reference_trace.cpp" \
  -L"${build_dir}" -llib_open_car_dynamics_cpp \
  -o "${binary}"

export LD_LIBRARY_PATH="${build_dir}:${LD_LIBRARY_PATH:-}"

if [[ "${1:-}" == "--timing" ]]; then
  "${binary}" --timing
else
  "${binary}" > "${repo_root}/java/ocd-models/src/test/resources/cpp_reference_trace.csv"
  echo "wrote java/ocd-models/src/test/resources/cpp_reference_trace.csv"
fi
