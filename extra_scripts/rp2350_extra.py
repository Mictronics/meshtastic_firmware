# trunk-ignore-all(flake8/F821)
# trunk-ignore-all(ruff/F821)
Import("env")

# FreeRTOS portmacro.h in the arduino-pico framework uses ++/-- on volatile (C++20 deprecated); C++ only flag.
env.Append(CXXFLAGS=["-Wno-volatile"])
