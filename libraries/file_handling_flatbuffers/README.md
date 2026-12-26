# file_handling_flatbuffers

Utilities to:
- generate C++ FlatBuffers headers from `.fbs` schemas,
- serialize and deserialize domain types to/from generated FlatBuffers types,
- save/load FlatBuffer payloads to/from files safely.

## 1) CMake FlatBuffers code generation

Code generation is implemented in:
- `cmake/FlatBuffersCodegen.cmake`

Main function:
- `generate_flatbuffer_sources(...)`

### Function signature and arguments

The function uses `cmake_parse_arguments` with:
- `SCHEMA_DIR` (required, one value)
- `GENERATED_DIR` (required, one value)
- `TARGET_NAME` (required, one value)
- `OUT_GENERATED_DIR` (optional, one value; output variable name)
- `OUT_GENERATED_HEADERS` (optional, one value; output variable name)
- `SCHEMAS` (required, multi value; explicit list of `.fbs` files)

### What it does

1. Finds `flatc` (`flatbuffers-compiler` package).
2. Computes generated header names as:
   - `${GENERATED_DIR}/${schema_basename}_generated.h`
3. Adds one custom command that runs:

```bash
flatc --cpp -I <SCHEMA_DIR> -o <GENERATED_DIR> <SCHEMAS...>
```

4. Adds a custom target `TARGET_NAME` that depends on those generated headers.
5. Optionally exports:
   - generated directory path via `OUT_GENERATED_DIR`
   - generated header list via `OUT_GENERATED_HEADERS`

### Current usage in this package

Defined in:
- `CMakeLists.txt`

Pattern:
- set root output dir (`FLATBUFFERS_GENERATED_ROOT_DIR`)
- call `generate_flatbuffer_sources(...)`
- add `add_dependencies(<lib> ${PROJECT_NAME}_generated)` for libraries that include generated headers
- expose generated include path with:
  - `$<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>`

This supports includes like:
- `#include <file_handling_flatbuffers/TempMap_generated.h>`

### Corner cases and caveats

- Only files listed in `SCHEMAS` are tracked as `DEPENDS`.
  - If `A.fbs` includes `B.fbs`, but `B.fbs` is not listed in `SCHEMAS`, changing `B.fbs` may not retrigger generation.
  - Recommendation: list all schema files explicitly in `SCHEMAS`.
- Header names are derived from basename (`NAME_WE`).
  - Two schemas with the same basename in different directories would collide.
- The custom command generates all listed headers in one `flatc` call.
  - This is simple and consistent, but all outputs share one generation step.

---

## 2) Serialization / deserialization conventions

### Naming and shape

- Serializer:
  - `serializeX(flatbuffers::FlatBufferBuilder&, const X&)`
- Deserializer:
  - `deserializeX(const file_handling::fbs::X&)`
- Fallible functions return:
  - `tl::expected<..., FileErrorDescriptor>`

### Error handling conventions

- Use `FileErrorDescriptor` everywhere.
- Prefer:
  - `kInvalidRequest` for bad caller input / invalid enum value passed in
  - `kMalformedFileContent` for broken/null/mismatched serialized content
- Bubble nested errors with `tl::unexpected(child.error())`.

### Data ownership and layout conventions

- Keep serialization functions focused on conversion only.
- For matrix payloads, current implementation assumes contiguous Eigen storage and copies raw values efficiently.
- For optional FlatBuffers fields:
  - serialize only when value exists
  - treat mandatory missing fields as `kMalformedFileContent`

### Includes and dependencies

- Include generated headers from `file_handling_flatbuffers/<Schema>_generated.h`.
- Keep domain-specific serializers in dedicated files:
  - `serialization_linear_algebra.*`
  - `serialization_geodetics.*`
  - `serialization_kinematics.*`
  - `serialization_point_clouds.*`
  - `serialization_time.*`
  - `serialization_temp_map.*`

---

## 3) How to use `file_io`

Generic file I/O helpers:
- `include/file_handling_flatbuffers/file_io.hpp`
- `src/file_handling_flatbuffers/file_io.cpp`

### Low-level helpers

- `readBytesFromFile(path) -> expected<vector<uint8_t>, FileErrorDescriptor>`
- `writeBytesToFile(path, data, size) -> expected<void, FileErrorDescriptor>`

### Generic FlatBuffer save/load helpers

- `saveFlatbufferToFile(object, path, serializeFn)`
- `loadFlatbufferFromFile<FbType, DomainType>(path, deserializeFn)`

`serializeFn` contract:
- input: `(flatbuffers::FlatBufferBuilder&, const DomainType&)`
- output: `tl::expected<flatbuffers::Offset<FbType>, FileErrorDescriptor>`

`deserializeFn` contract:
- input: `(const FbType&)`
- output: `tl::expected<DomainType, FileErrorDescriptor>`

### Example: save/load TempMap through generic helpers

Used by:
- `temp_map_file_io.cpp`

Save:
```cpp
return saveFlatbufferToFile(
    tempMap, filePath,
    [](flatbuffers::FlatBufferBuilder& builder, const TempMap& mapToSerialize) {
      return serializeTempMap(builder, mapToSerialize);
    });
```

Load:
```cpp
return loadFlatbufferFromFile<file_handling::fbs::TempMap, TempMap>(
    filePath,
    [&mapFrameId](const file_handling::fbs::TempMap& serializedMap) {
      return deserializeTempMap(serializedMap, mapFrameId);
    });
```

### Notes

- `loadFlatbufferFromFile` currently checks only:
  - file read success
  - non-empty file
  - `GetRoot<...>`
- It intentionally does not run identifier verification or `flatbuffers::Verifier`.

