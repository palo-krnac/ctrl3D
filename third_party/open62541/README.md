# open62541 (OPC UA)

The OPC UA stack of ctrl3D's virtual commissioning: [open62541](https://github.com/open62541/open62541)
v1.4.9, as its single-file amalgamation (architecture-independent, encryption with mbedTLS, reduced
namespace zero), unchanged. Licensed under the Mozilla Public License 2.0 (`LICENSE`).

Generated with:

    cmake -S open62541 -B build -DUA_ENABLE_AMALGAMATION=ON -DUA_AMALGAMATION_MULTIARCH=ON \
          -DUA_ENABLE_ENCRYPTION=MBEDTLS -DUA_NAMESPACE_ZERO=REDUCED
    cmake --build build --target open62541-amalgamation-source open62541-amalgamation-header

mbedTLS (v3.6.2, Apache 2.0) is fetched by CMake when ctrl3D is configured.
