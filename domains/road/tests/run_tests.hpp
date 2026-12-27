#pragma once

#include <cstdlib>
#include <cstddef>
#include <iostream>
#include <span>
#include <string>

namespace road_fixture {

// `argv[1]` and `argv[2]` name one shard ("0 6" is the first of six), so the
// suite can run as several processes. Without them every test runs.
template <typename Test>
int RunTests(std::span<const Test> tests, const char* suite, int argc,
             char** argv) {
  std::size_t shard = 0;
  std::size_t shard_count = 1;
  if (argc == 3) {
    shard = std::strtoull(argv[1], nullptr, 10);
    shard_count = std::strtoull(argv[2], nullptr, 10);
  }
  if ((argc != 1 && argc != 3) || shard >= shard_count) {
    std::cerr << "usage: " << suite << " [shard shard_count]\n";
    return 2;
  }
  std::size_t ran = 0;
  std::size_t failed = 0;
  for (std::size_t index = shard; index < tests.size(); index += shard_count) {
    std::string failure;
    const bool ok = tests[index].run(failure);
    ++ran;
    std::cout << (ok ? "[PASS] " : "[FAIL] ") << tests[index].name << std::endl;
    if (!ok) {
      std::cerr << "  reason: " << failure << '\n';
      ++failed;
    }
  }
  if (failed != 0) return 1;
  std::cout << suite << " passed (" << ran << " of " << tests.size()
            << " cases)\n";
  return 0;
}

} // namespace road_fixture
