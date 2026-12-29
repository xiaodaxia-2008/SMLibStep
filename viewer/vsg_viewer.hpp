// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <vsg/maths/vec3.h>
#include <vsg/maths/vec4.h>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace smlib_step_viewer
{

struct VulkanDeviceHandles
{
    void* instance = nullptr;
    void* physical_device = nullptr;
    void* device = nullptr;
    void* graphics_queue = nullptr;
    uint32_t graphics_queue_family = 0;
};

struct SolidMesh
{
    std::vector<vsg::vec3> tri_verts;   // 3 vertices per triangle
    std::vector<vsg::vec3> tri_normals; // 3 normals per triangle
    std::vector<vsg::vec4> tri_colors;  // optional per-vertex color (same size as tri_verts)
    std::vector<vsg::vec3> edge_verts;  // 2 vertices per line segment
    std::vector<vsg::vec4> edge_colors; // optional per-vertex line color (same size as edge_verts)
    vsg::vec4 color{0.32f, 0.58f, 0.84f, 1.0f};
};

enum class ViewPreset
{
    Isometric,
    Front,
    Top,
    Right
};

class VsgViewer
{
public:
    VsgViewer();
    ~VsgViewer();

    VsgViewer(const VsgViewer&) = delete;
    VsgViewer& operator=(const VsgViewer&) = delete;

    bool InitDevice(const std::vector<const char*>& extra_instance_extensions,
                    const std::vector<const char*>& extra_device_extensions,
                    std::string& error_out);
    void Shutdown();

    VulkanDeviceHandles DeviceHandles() const;
    std::mutex& QueueMutex();

    void SetScene(std::vector<SolidMesh> solids, bool reset_camera = true);
    void ClearScene();

    void SetHighlightedIndices(std::vector<size_t> indices);
    void ClearHighlight();

    void Resize(int width, int height);
    bool RenderIfNeeded(bool& image_view_changed);
    void ReleaseRetiredTargets();

    uint64_t ColorImageViewHandle() const;
    int Width() const;
    int Height() const;

    void Orbit(float delta_x, float delta_y);
    void Pan(float delta_x, float delta_y);
    void Zoom(float wheel_delta);
    void FitAll();
    void SetViewPreset(ViewPreset preset);

    void SetWireframe(bool enabled);
    bool Wireframe() const;

    void SetShowGrid(bool enabled);
    bool ShowGrid() const;

    void SetDarkTheme(bool dark);
    bool DarkTheme() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace smlib_step_viewer
