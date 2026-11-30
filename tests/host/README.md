# Host tests

Unity tests for HAL-free firmware code, built and run on the PC.

```
cmake -S tests/host -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

- `test_<name>.c` becomes a test once it calls `UNITY_BEGIN`, and is linked with `<name>.c` from `firmware/joint/app`, `firmware/power_node/app` or `shared/can_protocol`.
- If the module also calls other modules, list them in the test file: `// HOST_TEST_LINKS: pi_controller trajectory`.
- Each test file needs `setUp`, `tearDown` and `main`.
