#include "ci_cpp/ExampleClass.hpp"

namespace ci_cpp {

ExampleClass::ExampleClass(std::string name) : name_(std::move(name)) {
}

std::string ExampleClass::getName() const {
  return name_;
}

void ExampleClass::setName(std::string name) {
  name_ = std::move(name);
}

std::string ExampleClass::greet() const {
  return "Hello, " + name_ + "!";
}

}  // namespace ci_cpp
