#include <gtest/gtest.h>

#include "ci_cpp/ExampleClass.hpp"

// Test case for the constructor
TEST(ExampleClassTest, Constructor) {
  ci_cpp::ExampleClass example("TestName");
  EXPECT_EQ(example.getName(), "TestName");
}

// Test case for getName and setName methods
TEST(ExampleClassTest, GetNameSetNameMethods) {
  ci_cpp::ExampleClass example("InitialName");

  example.setName("TestName");
  EXPECT_EQ(example.getName(), "TestName");

  example.setName("AnotherName");
  EXPECT_EQ(example.getName(), "AnotherName");
}

// Test case for the greet method
TEST(ExampleClassTest, GreetMethod) {
  ci_cpp::ExampleClass example("InitialName");

  example.setName("TestName");
  EXPECT_EQ(example.greet(), "Hello, TestName!");

  example.setName("AnotherName");
  EXPECT_EQ(example.greet(), "Hello, AnotherName!");
}