#include <cerrno>
#include <cmath>
#include <map>
#include <poll.h>
#include <sstream>
#include <unistd.h>
#include <vector>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

bool read_line(std::string& line) {
  line.clear();
  while (moveit_lab::running()) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int ready = poll(&input, 1, 100);
    if (ready < 0 && errno == EINTR) continue;
    moveit_lab::require(ready >= 0, "Cannot poll standard input");
    if (!ready) continue;
    char character;
    const auto count = read(STDIN_FILENO, &character, 1);
    if (count < 0 && errno == EINTR) continue;
    moveit_lab::require(count >= 0, "Cannot read standard input");
    if (!count) return !line.empty();
    if (character == '\n') return true;
    if (character != '\r') line += character;
  }
  return false;
}

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "moveit_console", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    std::map<std::string, std::vector<double>> goals;
    const auto current = [&] {
      auto state = arm.getCurrentState(10);
      moveit_lab::require(state != nullptr, "No current robot state");
      std::vector<double> values;
      state->copyJointGroupPositions("xarm", values);
      return values;
    };
    const auto print = [](const std::vector<double>& values) {
      for (double value : values) std::cout << value << ' ';
      std::cout << '\n';
    };
    std::cout << "Commands: use xarm | current | rec NAME | NAME = SAVED | "
                 "NAME[INDEX] = VALUE | go NAME | quit\n";
    std::string line;
    while (moveit_lab::running()) {
      std::cout << "moveit> " << std::flush;
      if (!read_line(line)) break;
      std::istringstream input(line);
      std::string command, argument;
      if (!(input >> command)) continue;
      if (command == "quit" && (input >> std::ws).eof()) break;
      if (command == "current" && (input >> std::ws).eof()) {
        print(current());
        continue;
      }
      if (command == "use" && input >> argument && argument == "xarm" &&
          (input >> std::ws).eof()) {
        std::cout << "Planning group: xarm\n";
        continue;
      }
      if (command == "rec" && input >> argument && (input >> std::ws).eof()) {
        goals[argument] = current();
        print(goals[argument]);
        continue;
      }
      if (command == "go" && input >> argument && (input >> std::ws).eof() && goals.count(argument)) {
        moveit_lab::require(arm.setJointValueTarget(goals.at(argument)), "Joint goal is outside limits");
        moveit_lab::execute(arm, "Reached " + argument);
        print(current());
        continue;
      }
      std::string equals;
      if (input >> equals && equals == "=") {
        const auto bracket = command.find('[');
        if (bracket == std::string::npos && input >> argument &&
            (input >> std::ws).eof() && goals.count(argument)) {
          goals[command] = goals.at(argument);
          continue;
        }
        const std::string name = command.substr(0, bracket);
        std::istringstream indexed(bracket == std::string::npos ? "" : command.substr(bracket + 1));
        std::size_t index;
        char closing;
        double value;
        if (indexed >> index >> closing && closing == ']' && (indexed >> std::ws).eof() &&
            input >> value && (input >> std::ws).eof() && std::isfinite(value) &&
            goals.count(name) && index < goals.at(name).size()) {
          goals[name][index] = value;
          continue;
        }
      }
      std::cerr << "Invalid command or unknown target. Use xarm; record a target before editing or moving it.\n";
    }
  });
}
