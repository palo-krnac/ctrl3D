#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ctrl3d::geom {

// Triangle mesh for display. positions holds x, y, z triples.
struct Mesh {
    std::vector<float> positions;
    std::vector<std::uint32_t> indices;

    bool empty() const { return indices.empty(); }
    std::size_t triangleCount() const { return indices.size() / 3; }
};

// Opaque handle to an exact (B-rep) shape owned by the kernel.
class Shape {
public:
    Shape() = default;
    explicit Shape(std::shared_ptr<void> impl) : m_impl(std::move(impl)) {}

    bool isNull() const { return m_impl == nullptr; }
    const std::shared_ptr<void>& impl() const { return m_impl; }

private:
    std::shared_ptr<void> m_impl;
};

// The single interface to the geometry kernel. Nothing outside this layer
// includes kernel headers, so the kernel can be replaced here alone.
class Kernel {
public:
    virtual ~Kernel() = default;

    virtual std::string name() const = 0;
    virtual bool isExact() const = 0;

    virtual Shape makeBox(double dx, double dy, double dz) = 0;
    virtual Mesh tessellate(const Shape& shape, double linearDeflection = 0.1) = 0;
    virtual bool exportStep(const Shape& shape, const std::string& path) = 0;
};

std::unique_ptr<Kernel> createKernel();

}  // namespace ctrl3d::geom
