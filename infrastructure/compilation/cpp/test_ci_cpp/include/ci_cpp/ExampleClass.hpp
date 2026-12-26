#pragma once

#include <string>

namespace ci_cpp {

class ExampleClass {
 public:
  explicit ExampleClass(std::string name);

  // Returns the name of the test class
  std::string getName() const;

  // Sets a new name for the test class
  void setName(std::string name);

  // Returns a greeting message
  std::string greet() const;

 private:
  std::string name_;
};

}  // namespace ci_cpp
