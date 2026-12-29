// SPDX-License-Identifier: Apache-2.0
#include "vsg_viewer.hpp"

#include <vsg/all.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace smlib_step_viewer
{

namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

struct Quat
{
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    static Quat FromAxisAngle(const vsg::dvec3& axis, double angle_rad)
    {
        const double len = vsg::length(axis);
        if (len < 1e-12) {
            return {};
        }
        const vsg::dvec3 n = axis / len;
        const double half = 0.5 * angle_rad;
        const double s = std::sin(half);
        return {std::cos(half), n.x * s, n.y * s, n.z * s};
    }

    Quat Normalized() const
    {
        const double len = std::sqrt(w * w + x * x + y * y + z * z);
        if (len < 1e-15) {
            return {};
        }
        return {w / len, x / len, y / len, z / len};
    }

    Quat operator*(const Quat& b) const
    {
        return {
            w * b.w - x * b.x - y * b.y - z * b.z,
            w * b.x + x * b.w + y * b.z - z * b.y,
            w * b.y - x * b.z + y * b.w + z * b.x,
            w * b.z + x * b.y - y * b.x + z * b.w,
        };
    }

    vsg::dvec3 Rotate(const vsg::dvec3& v) const
    {
        const vsg::dvec3 u(x, y, z);
        const vsg::dvec3 t = vsg::cross(u, v) * 2.0;
        return v + t * w + vsg::cross(u, t);
    }
};

struct Aabb
{
    vsg::dvec3 min{std::numeric_limits<double>::max(),
                   std::numeric_limits<double>::max(),
                   std::numeric_limits<double>::max()};
    vsg::dvec3 max{-std::numeric_limits<double>::max(),
                   -std::numeric_limits<double>::max(),
                   -std::numeric_limits<double>::max()};

    bool IsValid() const
    {
        return min.x <= max.x && min.y <= max.y && min.z <= max.z;
    }

    void Expand(const vsg::vec3& p)
    {
        min.x = std::min(min.x, static_cast<double>(p.x));
        min.y = std::min(min.y, static_cast<double>(p.y));
        min.z = std::min(min.z, static_cast<double>(p.z));
        max.x = std::max(max.x, static_cast<double>(p.x));
        max.y = std::max(max.y, static_cast<double>(p.y));
        max.z = std::max(max.z, static_cast<double>(p.z));
    }

    vsg::dvec3 Center() const
    {
        return (min + max) * 0.5;
    }

    double Diagonal() const
    {
        return IsValid() ? vsg::length(max - min) : 0.0;
    }
};

vsg::ref_ptr<vsg::RenderPass> CreateOffscreenRenderPass(vsg::Device* device,
                                                        VkFormat color_format,
                                                        VkFormat depth_format)
{
    vsg::AttachmentDescription color_att = vsg::defaultColorAttachment(color_format);
    color_att.samples = VK_SAMPLE_COUNT_1_BIT;
    color_att.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color_att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color_att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color_att.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    vsg::AttachmentDescription depth_att = vsg::defaultDepthAttachment(depth_format);
    depth_att.samples = VK_SAMPLE_COUNT_1_BIT;
    depth_att.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth_att.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth_att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    depth_att.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

    vsg::RenderPass::Attachments attachments{color_att, depth_att};
    vsg::AttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    vsg::AttachmentReference depth_ref{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};

    vsg::SubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachments.push_back(color_ref);
    subpass.depthStencilAttachments.push_back(depth_ref);

    vsg::SubpassDependency dep_in{};
    dep_in.srcSubpass = VK_SUBPASS_EXTERNAL;
    dep_in.dstSubpass = 0;
    dep_in.srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    dep_in.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                          VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    dep_in.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
    dep_in.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                           VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    dep_in.dependencyFlags = VK_DEPENDENCY_BY_REGION_BIT;

    vsg::SubpassDependency dep_out{};
    dep_out.srcSubpass = 0;
    dep_out.dstSubpass = VK_SUBPASS_EXTERNAL;
    dep_out.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dep_out.dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    dep_out.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    dep_out.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    dep_out.dependencyFlags = VK_DEPENDENCY_BY_REGION_BIT;

    return vsg::RenderPass::create(
        device,
        attachments,
        vsg::RenderPass::Subpasses{subpass},
        vsg::RenderPass::Dependencies{dep_in, dep_out});
}

vsg::ref_ptr<vsg::Node> BuildInfiniteGridNode(vsg::ref_ptr<vsg::vec4Array>& ubo_out,
                                              vsg::ref_ptr<vsg::DescriptorBuffer>& ubo_desc_out)
{
    static const char* kGridVert = R"glsl(
#version 450
layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(set = 0, binding = 0) uniform GridUBO {
    vec4 eye_and_dist;
    vec4 center_and_fade;
    vec4 minor_color;
    vec4 major_color;
    vec4 axis_x_color;
    vec4 axis_y_color;
} u_grid;

layout(location = 0) in vec3 inPos;
layout(location = 0) out vec3 vWorldPos;

void main() {
    float halfSize = u_grid.center_and_fade.z * 1.15;
    vec3 wp = vec3(u_grid.center_and_fade.xy + inPos.xy * halfSize, -0.02);
    vWorldPos = wp;
    gl_Position = pc.projection * pc.modelView * vec4(wp, 1.0);
}
)glsl";

    static const char* kGridFrag = R"glsl(
#version 450
layout(set = 0, binding = 0) uniform GridUBO {
    vec4 eye_and_dist;
    vec4 center_and_fade;
    vec4 minor_color;
    vec4 major_color;
    vec4 axis_x_color;
    vec4 axis_y_color;
} u_grid;

layout(location = 0) in vec3 vWorldPos;
layout(location = 0) out vec4 outColor;

float gridCoverage(vec2 p, float stepSize, float widthPx) {
    vec2 coord = p / stepSize;
    vec2 deriv = max(fwidth(coord), vec2(1e-6));
    vec2 grid = abs(fract(coord - 0.5) - 0.5) / deriv;
    float line = min(grid.x, grid.y);
    return 1.0 - smoothstep(widthPx - 0.5, widthPx + 0.5, line);
}

void main() {
    vec2 p = vWorldPos.xy;
    float dist = max(u_grid.eye_and_dist.w, 1e-3);

    float logStep = log(max(dist * 0.04, 1e-4)) / log(10.0);
    float lod = floor(logStep);
    float frac = fract(logStep);

    float step0 = pow(10.0, lod);
    float step1 = step0 * 10.0;
    float step2 = step1 * 10.0;

    float g0 = gridCoverage(p, step0, 1.0) * (1.0 - frac);
    float g1 = gridCoverage(p, step1, 1.15);
    float g2 = gridCoverage(p, step2, 1.35);

    vec3 col = u_grid.minor_color.rgb;
    float a = g0 * u_grid.minor_color.a;

    float majorMask = max(g1 * 0.85, g2);
    float majorAlpha = majorMask * u_grid.major_color.a;
    if (majorAlpha > a) {
        col = mix(col, u_grid.major_color.rgb, clamp(majorMask, 0.0, 1.0));
        a = majorAlpha;
    }

    vec2 dp = max(fwidth(p), vec2(1e-6));
    float axX = 1.0 - smoothstep(0.9, 1.9, abs(p.y) / dp.y);
    float axY = 1.0 - smoothstep(0.9, 1.9, abs(p.x) / dp.x);
    if (axX > 0.001) {
        col = mix(col, u_grid.axis_x_color.rgb, axX);
        a = max(a, axX * u_grid.axis_x_color.a);
    }
    if (axY > 0.001) {
        col = mix(col, u_grid.axis_y_color.rgb, axY);
        a = max(a, axY * u_grid.axis_y_color.a);
    }

    float fadeR = max(u_grid.center_and_fade.z, 1.0);
    float radial = length(p - u_grid.center_and_fade.xy) / fadeR;
    float radialFade = 1.0 - smoothstep(0.28, 0.96, radial);

    float angleFade = 1.0;
    vec3 vd = normalize(u_grid.eye_and_dist.xyz - vWorldPos);
    angleFade = smoothstep(0.015, 0.16, abs(vd.z));

    a *= radialFade * angleFade;
    if (a < 0.002) {
        discard;
    }
    outColor = vec4(col, a);
}
)glsl";

    auto vert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", kGridVert);
    auto frag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kGridFrag);
    vsg::ShaderStages stages{vert, frag};

    vsg::DescriptorSetLayoutBindings bindings{
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1,
         VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    auto dsl = vsg::DescriptorSetLayout::create(bindings);

    vsg::PushConstantRanges push_ranges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}};
    auto layout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{dsl}, push_ranges);

    vsg::VertexInputState::Bindings v_bindings{{0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX}};
    vsg::VertexInputState::Attributes v_attrs{{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}};

    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_NONE;

    VkPipelineColorBlendAttachmentState att{};
    att.blendEnable = VK_TRUE;
    att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    att.colorBlendOp = VK_BLEND_OP_ADD;
    att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
    att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    att.alphaBlendOp = VK_BLEND_OP_ADD;
    att.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    auto blend = vsg::ColorBlendState::create(vsg::ColorBlendState::ColorBlendAttachments{att});

    auto depth = vsg::DepthStencilState::create();
    depth->depthTestEnable = VK_TRUE;
    depth->depthWriteEnable = VK_FALSE;

    vsg::GraphicsPipelineStates states{
        vsg::VertexInputState::create(v_bindings, v_attrs),
        vsg::InputAssemblyState::create(),
        raster,
        vsg::MultisampleState::create(),
        blend,
        depth};

    auto pipeline = vsg::GraphicsPipeline::create(layout, stages, states);
    auto bind_pipe = vsg::BindGraphicsPipeline::create(pipeline);

    ubo_out = vsg::vec4Array::create(6, vsg::vec4(0.0f, 0.0f, 0.0f, 1.0f));
    ubo_out->properties.dataVariance = vsg::DYNAMIC_DATA;
    ubo_desc_out = vsg::DescriptorBuffer::create(ubo_out, 0);
    auto desc_set = vsg::DescriptorSet::create(dsl, vsg::Descriptors{ubo_desc_out});
    auto bind_ds = vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, desc_set);

    auto sg = vsg::StateGroup::create();
    sg->add(bind_pipe);
    sg->add(bind_ds);

    auto quad = vsg::vec3Array::create(6);
    (*quad)[0] = {-1.0f, -1.0f, 0.0f};
    (*quad)[1] = {1.0f, -1.0f, 0.0f};
    (*quad)[2] = {1.0f, 1.0f, 0.0f};
    (*quad)[3] = {-1.0f, -1.0f, 0.0f};
    (*quad)[4] = {1.0f, 1.0f, 0.0f};
    (*quad)[5] = {-1.0f, 1.0f, 0.0f};

    auto vd = vsg::VertexDraw::create();
    vd->assignArrays(vsg::DataList{quad});
    vd->vertexCount = 6;
    vd->instanceCount = 1;
    sg->addChild(vd);
    return sg;
}

vsg::ref_ptr<vsg::Node> BuildSolidNode(const SolidMesh& solid,
                                       bool wireframe,
                                       const vsg::vec4* override_color = nullptr,
                                       bool highlight = false)
{
    auto shader_set = vsg::createPhongShaderSet();
    auto cfg = vsg::GraphicsPipelineConfigurator::create(shader_set);

    struct SetRaster : public vsg::Visitor
    {
        bool wire;
        bool is_hl;
        explicit SetRaster(bool w, bool h) : wire(w), is_hl(h) {}
        void apply(vsg::Object& o) override { o.traverse(*this); }
        void apply(vsg::RasterizationState& rs) override
        {
            rs.polygonMode = wire ? VK_POLYGON_MODE_LINE : VK_POLYGON_MODE_FILL;
            rs.cullMode = VK_CULL_MODE_NONE;
            rs.lineWidth = 1.0f;
            if (!wire) {
                rs.depthBiasEnable = VK_TRUE;
                // Reverse-Z (D32_SFLOAT): gentle negative bias keeps edges crisp
                // over coplanar faces without pulling occluded lines through thin walls.
                rs.depthBiasConstantFactor = is_hl ? -1.5f : -3.0f;
                rs.depthBiasSlopeFactor = is_hl ? -1.5f : -3.0f;
            }
        }
    };

    SetRaster sr(wireframe, highlight);
    cfg->accept(sr);

    const size_t nv = solid.tri_verts.size();
    const bool has_vertex_colors = (!override_color && solid.tri_colors.size() == nv);
    auto v_arr = vsg::vec3Array::create(nv);
    auto n_arr = vsg::vec3Array::create(nv);
    auto t_arr = vsg::vec2Array::create(nv, vsg::vec2(0.0f, 0.0f));
    auto c_arr = vsg::vec4Array::create(nv, vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f));
    for (size_t i = 0; i < nv; ++i) {
        (*v_arr)[i] = solid.tri_verts[i];
        (*n_arr)[i] = solid.tri_normals[i];
        if (has_vertex_colors) {
            (*c_arr)[i] = solid.tri_colors[i];
        }
    }

    vsg::DataList arrays;
    cfg->assignArray(arrays, "vsg_Vertex", VK_VERTEX_INPUT_RATE_VERTEX, v_arr);
    cfg->assignArray(arrays, "vsg_Normal", VK_VERTEX_INPUT_RATE_VERTEX, n_arr);
    cfg->assignArray(arrays, "vsg_TexCoord0", VK_VERTEX_INPUT_RATE_VERTEX, t_arr);
    cfg->assignArray(arrays, "vsg_Color", VK_VERTEX_INPUT_RATE_VERTEX, c_arr);

    auto mat = vsg::PhongMaterialValue::create();
    const vsg::vec4 mat_col = override_color
                                  ? *override_color
                                  : (has_vertex_colors ? vsg::vec4(1.0f, 1.0f, 1.0f, 1.0f) : solid.color);
    mat->value().ambient = mat_col;
    mat->value().diffuse = mat_col;
    mat->value().specular.set(0.28f, 0.28f, 0.30f, 1.0f);
    mat->value().shininess = 40.0f;
    cfg->assignDescriptor("material", mat);
    cfg->init();

    auto sg = vsg::StateGroup::create();
    cfg->copyTo(sg);

    auto vd = vsg::VertexDraw::create();
    vd->assignArrays(arrays);
    vd->vertexCount = static_cast<uint32_t>(nv);
    vd->instanceCount = 1;
    sg->addChild(vd);
    return sg;
}

vsg::ref_ptr<vsg::Node> BuildEdgesNode(const std::vector<vsg::vec3>& edge_verts,
                                       const std::vector<vsg::vec4>& edge_colors,
                                       bool dark_theme,
                                       const vsg::vec4* override_color = nullptr,
                                       bool highlight = false)
{
    static const char* kEdgeVert = R"glsl(
#version 450
layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec4 inColor;
layout(location = 0) out vec4 vColor;

void main() {
    vec4 clip = pc.projection * (pc.modelView * vec4(inPos, 1.0));
    // Reverse-Z (near=1, far=0): subtle depth pull + tiny NDC floor to avoid
    // Z-fighting on coincident curves without poking through behind thin surfaces.
    if (clip.w > 0.0 && clip.z > 0.0) {
        float ndc_z = clip.z / clip.w;
        ndc_z = min(1.0, max(ndc_z * 1.003, ndc_z + 4.0e-6));
        clip.z = ndc_z * clip.w;
    }
    gl_Position = clip;
    vColor = inColor;
}
)glsl";

    static const char* kEdgeVertHl = R"glsl(
#version 450
layout(push_constant) uniform PushConstants {
    mat4 projection;
    mat4 modelView;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec4 inColor;
layout(location = 0) out vec4 vColor;

void main() {
    vec4 clip = pc.projection * (pc.modelView * vec4(inPos, 1.0));
    if (clip.w > 0.0 && clip.z > 0.0) {
        float ndc_z = clip.z / clip.w;
        ndc_z = min(1.0, max(ndc_z * 1.005, ndc_z + 6.0e-6));
        clip.z = ndc_z * clip.w;
    }
    gl_Position = clip;
    vColor = inColor;
}
)glsl";

    static const char* kEdgeFrag = R"glsl(
#version 450
layout(location = 0) in vec4 vColor;
layout(location = 0) out vec4 outColor;

void main() {
    outColor = vColor;
}
)glsl";

    auto vert = vsg::ShaderStage::create(VK_SHADER_STAGE_VERTEX_BIT, "main", highlight ? kEdgeVertHl : kEdgeVert);
    auto frag = vsg::ShaderStage::create(VK_SHADER_STAGE_FRAGMENT_BIT, "main", kEdgeFrag);
    vsg::ShaderStages stages{vert, frag};

    vsg::PushConstantRanges push_ranges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}};
    auto layout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{}, push_ranges);

    vsg::VertexInputState::Bindings v_bindings{
        {0, sizeof(vsg::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
        {1, sizeof(vsg::vec4), VK_VERTEX_INPUT_RATE_VERTEX}};
    vsg::VertexInputState::Attributes v_attrs{
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
        {1, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 0}};

    auto ias = vsg::InputAssemblyState::create();
    ias->topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;

    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_NONE;
    raster->lineWidth = 1.0f;

    VkPipelineColorBlendAttachmentState att{};
    att.blendEnable = VK_FALSE;
    att.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                         VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    auto blend = vsg::ColorBlendState::create(vsg::ColorBlendState::ColorBlendAttachments{att});

    auto depth = vsg::DepthStencilState::create();
    depth->depthTestEnable = VK_TRUE;
    depth->depthWriteEnable = VK_FALSE;
    depth->depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;

    vsg::GraphicsPipelineStates states{
        vsg::VertexInputState::create(v_bindings, v_attrs),
        ias,
        raster,
        vsg::MultisampleState::create(),
        blend,
        depth};

    auto pipeline = vsg::GraphicsPipeline::create(layout, stages, states);
    auto bind_pipe = vsg::BindGraphicsPipeline::create(pipeline);

    const size_t nv = edge_verts.size();
    auto v_arr = vsg::vec3Array::create(nv);
    const vsg::vec4 edge_col = override_color
                                   ? *override_color
                                   : (dark_theme ? vsg::vec4(0.07f, 0.09f, 0.12f, 1.0f)
                                                 : vsg::vec4(0.14f, 0.17f, 0.22f, 1.0f));
    auto c_arr = vsg::vec4Array::create(nv, edge_col);
    const bool use_per_vert_col = (!override_color && edge_colors.size() == nv);
    for (size_t i = 0; i < nv; ++i) {
        (*v_arr)[i] = edge_verts[i];
        if (use_per_vert_col) {
            (*c_arr)[i] = edge_colors[i];
        }
    }

    auto sg = vsg::StateGroup::create();
    sg->add(bind_pipe);

    auto vd = vsg::VertexDraw::create();
    vd->assignArrays(vsg::DataList{v_arr, c_arr});
    vd->vertexCount = static_cast<uint32_t>(nv);
    vd->instanceCount = 1;
    sg->addChild(vd);
    return sg;
}

Quat IsoOrientation()
{
    return (Quat::FromAxisAngle({0.0, 0.0, 1.0}, 135.0 * kDegToRad) *
            Quat::FromAxisAngle({1.0, 0.0, 0.0}, 58.0 * kDegToRad))
        .Normalized();
}

} // namespace

struct VsgViewer::Impl
{
    struct RetiredTarget
    {
        vsg::ref_ptr<vsg::RecordAndSubmitTask> submit_task;
        vsg::ref_ptr<vsg::CommandGraph> command_graph;
        vsg::ref_ptr<vsg::RenderGraph> render_graph;
        vsg::ref_ptr<vsg::Framebuffer> framebuffer;
        vsg::ref_ptr<vsg::ImageView> color_image_view;
        vsg::ref_ptr<vsg::Image> color_image;
        vsg::ref_ptr<vsg::ImageView> depth_image_view;
        vsg::ref_ptr<vsg::Image> depth_image;
    };

    vsg::ref_ptr<vsg::Instance> instance;
    vsg::ref_ptr<vsg::PhysicalDevice> physical_device;
    vsg::ref_ptr<vsg::Device> device;
    vsg::ref_ptr<vsg::Queue> graphics_queue;
    uint32_t queue_family = 0;
    std::mutex queue_mutex;
    bool supports_wireframe = false;

    VkFormat color_format = VK_FORMAT_B8G8R8A8_UNORM;
    VkFormat depth_format = VK_FORMAT_D32_SFLOAT;

    int wanted_width = 1024;
    int wanted_height = 640;
    int width = 0;
    int height = 0;

    vsg::ref_ptr<vsg::RenderPass> render_pass;
    vsg::ref_ptr<vsg::Image> color_image;
    vsg::ref_ptr<vsg::ImageView> color_image_view;
    vsg::ref_ptr<vsg::Image> depth_image;
    vsg::ref_ptr<vsg::ImageView> depth_image_view;
    vsg::ref_ptr<vsg::Framebuffer> framebuffer;
    std::vector<RetiredTarget> retired_targets;

    vsg::ref_ptr<vsg::LookAt> look_at;
    vsg::ref_ptr<vsg::Perspective> perspective;
    vsg::ref_ptr<vsg::Camera> camera;
    vsg::ref_ptr<vsg::Group> scene_root;
    vsg::ref_ptr<vsg::RenderGraph> render_graph;
    vsg::ref_ptr<vsg::CommandGraph> command_graph;
    vsg::ref_ptr<vsg::RecordAndSubmitTask> submit_task;

    vsg::ref_ptr<vsg::Switch> grid_switch;
    vsg::ref_ptr<vsg::vec4Array> grid_ubo;
    vsg::ref_ptr<vsg::DescriptorBuffer> grid_ubo_desc;

    std::vector<SolidMesh> solids;
    std::vector<size_t> highlighted_indices;
    std::vector<vsg::ref_ptr<vsg::Node>> cached_normal_nodes;
    std::vector<vsg::ref_ptr<vsg::Node>> cached_highlight_nodes;
    bool base_nodes_dirty = true;
    Aabb scene_bounds;

    static constexpr double kFovYDeg = 38.0;
    vsg::dvec3 target{0.0, 0.0, 0.0};
    double distance = 120.0;
    Quat orientation = IsoOrientation();

    bool wireframe = false;
    bool show_grid = true;
    bool dark_theme = true;
    bool scene_dirty = true;
    bool dirty = true;

    void GetCameraBasis(vsg::dvec3& right, vsg::dvec3& up, vsg::dvec3& back) const
    {
        right = vsg::normalize(orientation.Rotate({1.0, 0.0, 0.0}));
        up = vsg::normalize(orientation.Rotate({0.0, 1.0, 0.0}));
        back = vsg::normalize(orientation.Rotate({0.0, 0.0, 1.0}));
    }

    void SyncInfiniteGridParams()
    {
        if (!grid_ubo || grid_ubo->size() < 6) {
            return;
        }
        vsg::dvec3 right, up, back;
        GetCameraBasis(right, up, back);
        const vsg::dvec3 eye = target + back * distance;
        const float fade_r = static_cast<float>(std::max(40.0, distance * 4.2));

        (*grid_ubo)[0] = vsg::vec4(static_cast<float>(eye.x), static_cast<float>(eye.y),
                                   static_cast<float>(eye.z), static_cast<float>(distance));
        (*grid_ubo)[1] = vsg::vec4(static_cast<float>(target.x), static_cast<float>(target.y),
                                   fade_r, 0.0f);
        if (dark_theme) {
            (*grid_ubo)[2] = vsg::vec4(0.34f, 0.38f, 0.45f, 0.14f);
            (*grid_ubo)[3] = vsg::vec4(0.44f, 0.49f, 0.57f, 0.26f);
            (*grid_ubo)[4] = vsg::vec4(0.84f, 0.36f, 0.38f, 0.34f);
            (*grid_ubo)[5] = vsg::vec4(0.32f, 0.76f, 0.44f, 0.34f);
        } else {
            (*grid_ubo)[2] = vsg::vec4(0.64f, 0.69f, 0.76f, 0.17f);
            (*grid_ubo)[3] = vsg::vec4(0.48f, 0.54f, 0.62f, 0.28f);
            (*grid_ubo)[4] = vsg::vec4(0.84f, 0.34f, 0.36f, 0.34f);
            (*grid_ubo)[5] = vsg::vec4(0.26f, 0.66f, 0.36f, 0.34f);
        }
        grid_ubo->dirty();
    }

    void UpdateCameraMatrices()
    {
        if (!look_at || !perspective || !camera) {
            return;
        }
        vsg::dvec3 right, up, back;
        GetCameraBasis(right, up, back);
        look_at->center = target;
        look_at->eye = target + back * distance;
        look_at->up = up;

        const double aspect = (height > 0)
                                  ? (static_cast<double>(width) / static_cast<double>(height))
                                  : 1.0;
        perspective->fieldOfViewY = kFovYDeg;
        perspective->aspectRatio = aspect;
        perspective->nearDistance = std::max(0.05, distance * 0.005);
        perspective->farDistance = std::max(500.0, distance * 25.0);
        camera->projectionMatrix = perspective;
        SyncInfiniteGridParams();
    }

    void RebuildSceneGraph()
    {
        scene_root = vsg::Group::create();

        // Studio 3-point lighting for crisp CAD shading
        auto amb = vsg::AmbientLight::create();
        amb->color.set(0.95f, 0.97f, 1.0f);
        amb->intensity = 0.38f;
        scene_root->addChild(amb);

        auto key_light = vsg::DirectionalLight::create();
        key_light->color.set(1.0f, 0.99f, 0.97f);
        key_light->intensity = 0.78f;
        key_light->direction = vsg::normalize(vsg::dvec3(-0.55, -0.45, -0.70));
        scene_root->addChild(key_light);

        auto fill_light = vsg::DirectionalLight::create();
        fill_light->color.set(0.84f, 0.90f, 1.0f);
        fill_light->intensity = 0.44f;
        fill_light->direction = vsg::normalize(vsg::dvec3(0.70, 0.55, 0.35));
        scene_root->addChild(fill_light);

        auto rim_light = vsg::DirectionalLight::create();
        rim_light->color.set(0.92f, 0.95f, 1.0f);
        rim_light->intensity = 0.26f;
        rim_light->direction = vsg::normalize(vsg::dvec3(0.25, -0.75, 0.60));
        scene_root->addChild(rim_light);

        const bool use_wire = wireframe && supports_wireframe;
        if (base_nodes_dirty || cached_normal_nodes.size() != solids.size()) {
            cached_normal_nodes.assign(solids.size(), {});
            cached_highlight_nodes.assign(solids.size(), {});
            for (size_t i = 0; i < solids.size(); ++i) {
                const auto& s = solids[i];
                auto g = vsg::Group::create();
                if (!s.tri_verts.empty()) {
                    g->addChild(BuildSolidNode(s, use_wire));
                }
                if ((!use_wire || s.tri_verts.empty()) && !s.edge_verts.empty()) {
                    g->addChild(BuildEdgesNode(s.edge_verts, s.edge_colors, dark_theme));
                }
                cached_normal_nodes[i] = g;
            }
            base_nodes_dirty = false;
        }
        const vsg::vec4 hl_solid_col(1.0f, 0.72f, 0.16f, 1.0f);
        const vsg::vec4 hl_edge_col(1.0f, 0.90f, 0.24f, 1.0f);
        for (size_t i = 0; i < solids.size(); ++i) {
            const bool is_hl = std::binary_search(highlighted_indices.begin(), highlighted_indices.end(), i);
            if (is_hl) {
                if (!cached_highlight_nodes[i]) {
                    const auto& s = solids[i];
                    auto g = vsg::Group::create();
                    if (!s.tri_verts.empty()) {
                        g->addChild(BuildSolidNode(s, use_wire, &hl_solid_col, true));
                    }
                    if ((!use_wire || s.tri_verts.empty()) && !s.edge_verts.empty()) {
                        g->addChild(BuildEdgesNode(s.edge_verts, s.edge_colors, dark_theme, &hl_edge_col, true));
                    }
                    cached_highlight_nodes[i] = g;
                }
                scene_root->addChild(cached_highlight_nodes[i]);
            } else {
                scene_root->addChild(cached_normal_nodes[i]);
            }
        }

        grid_switch = vsg::Switch::create();
        grid_switch->addChild(show_grid ? vsg::MASK_ALL : vsg::MASK_OFF,
                              BuildInfiniteGridNode(grid_ubo, grid_ubo_desc));
        scene_root->addChild(grid_switch);
        SyncInfiniteGridParams();

        scene_dirty = false;
    }

    void CompileGraph()
    {
        if (!device || !framebuffer || !camera) {
            return;
        }
        if (scene_dirty || !scene_root) {
            RebuildSceneGraph();
        }

        render_graph = vsg::RenderGraph::create();
        render_graph->framebuffer = framebuffer;
        render_graph->renderArea.offset = {0, 0};
        render_graph->renderArea.extent = {static_cast<uint32_t>(width),
                                           static_cast<uint32_t>(height)};
        render_graph->clearValues.resize(2);
        if (dark_theme) {
            render_graph->clearValues[0].color = {{0.11f, 0.13f, 0.16f, 1.0f}};
        } else {
            render_graph->clearValues[0].color = {{0.92f, 0.94f, 0.97f, 1.0f}};
        }
        render_graph->clearValues[1].depthStencil = {0.0f, 0}; // Reverse-Z

        auto view = vsg::View::create(camera, scene_root);
        render_graph->addChild(view);

        command_graph = vsg::CommandGraph::create(device, static_cast<int>(queue_family));
        command_graph->addChild(render_graph);

        vsg::CollectResourceRequirements collect;
        command_graph->accept(collect);
        command_graph->maxSlots = collect.requirements.maxSlots;

        submit_task = vsg::RecordAndSubmitTask::create(device, 1);
        submit_task->commandGraphs = {command_graph};
        submit_task->queue = graphics_queue;
        submit_task->transferTask = vsg::TransferTask::create(device, 1);
        submit_task->transferTask->transferQueue = graphics_queue;

        auto compile = vsg::CompileTraversal::create();
        compile->add(*framebuffer, submit_task->transferTask, view, collect.requirements);
        command_graph->accept(*compile);
        if (grid_ubo_desc) {
            submit_task->transferTask->assign(grid_ubo_desc->bufferInfoList);
        }

        std::lock_guard<std::mutex> lk(queue_mutex);
        if (compile->record()) {
            compile->waitForCompletion();
        }
    }

    bool RebuildOffscreenTarget(int new_w, int new_h)
    {
        if (!device || new_w <= 0 || new_h <= 0) {
            return false;
        }
        {
            std::lock_guard<std::mutex> lk(queue_mutex);
            vkDeviceWaitIdle(*device);
        }

        if (color_image_view || color_image || framebuffer) {
            retired_targets.push_back(RetiredTarget{
                submit_task, command_graph, render_graph, framebuffer,
                color_image_view, color_image, depth_image_view, depth_image});
        }

        width = new_w;
        height = new_h;

        auto c_img = vsg::Image::create();
        c_img->imageType = VK_IMAGE_TYPE_2D;
        c_img->format = color_format;
        c_img->extent = {static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1};
        c_img->mipLevels = 1;
        c_img->arrayLayers = 1;
        c_img->samples = VK_SAMPLE_COUNT_1_BIT;
        c_img->tiling = VK_IMAGE_TILING_OPTIMAL;
        c_img->usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        c_img->sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        c_img->initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        color_image = c_img;
        color_image_view = vsg::createImageView(device, color_image, VK_IMAGE_ASPECT_COLOR_BIT);

        auto d_img = vsg::Image::create();
        d_img->imageType = VK_IMAGE_TYPE_2D;
        d_img->format = depth_format;
        d_img->extent = {static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1};
        d_img->mipLevels = 1;
        d_img->arrayLayers = 1;
        d_img->samples = VK_SAMPLE_COUNT_1_BIT;
        d_img->tiling = VK_IMAGE_TILING_OPTIMAL;
        d_img->usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
        d_img->sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        d_img->initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        depth_image = d_img;
        depth_image_view = vsg::createImageView(device, depth_image, VK_IMAGE_ASPECT_DEPTH_BIT);

        if (!render_pass) {
            render_pass = CreateOffscreenRenderPass(device, color_format, depth_format);
        }

        vsg::ImageViews views{color_image_view, depth_image_view};
        framebuffer = vsg::Framebuffer::create(render_pass, views,
                                               static_cast<uint32_t>(width),
                                               static_cast<uint32_t>(height), 1);

        if (!look_at) {
            look_at = vsg::LookAt::create();
        }
        if (!perspective) {
            perspective = vsg::Perspective::create();
        }
        auto vp = vsg::ViewportState::create(VkExtent2D{
            static_cast<uint32_t>(width), static_cast<uint32_t>(height)});
        camera = vsg::Camera::create(perspective, look_at, vp);
        UpdateCameraMatrices();
        CompileGraph();
        return true;
    }
};

VsgViewer::VsgViewer() : m_impl(std::make_unique<Impl>()) {}
VsgViewer::~VsgViewer() { Shutdown(); }

bool VsgViewer::InitDevice(const std::vector<const char*>& extra_instance_extensions,
                           const std::vector<const char*>& extra_device_extensions,
                           std::string& error_out)
{
    try {
        vsg::Names inst_exts;
        for (const char* e : extra_instance_extensions) {
            if (e && std::find(inst_exts.begin(), inst_exts.end(), e) == inst_exts.end()) {
                inst_exts.push_back(e);
            }
        }
        vsg::Names layers;
        m_impl->instance = vsg::Instance::create(inst_exts, layers, VK_API_VERSION_1_2);

        const auto& phys_devices = m_impl->instance->getPhysicalDevices();
        vsg::ref_ptr<vsg::PhysicalDevice> best_phys;
        uint32_t best_family = 0;
        for (const auto& pd : phys_devices) {
            const int fam = pd->getQueueFamily(VK_QUEUE_GRAPHICS_BIT);
            if (fam < 0) {
                continue;
            }
            const auto& props = pd->getProperties();
            if (!best_phys || props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
                best_phys = pd;
                best_family = static_cast<uint32_t>(fam);
                if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
                    break;
                }
            }
        }
        if (!best_phys) {
            error_out = "No Vulkan physical device with graphics queue found.";
            return false;
        }
        m_impl->physical_device = best_phys;
        m_impl->queue_family = best_family;

        vsg::Names dev_exts;
        for (const char* e : extra_device_extensions) {
            if (e && std::find(dev_exts.begin(), dev_exts.end(), e) == dev_exts.end()) {
                dev_exts.push_back(e);
            }
        }

        auto features = vsg::DeviceFeatures::create();
        const auto supported = best_phys->getFeatures();
        if (supported.fillModeNonSolid) {
            features->get().fillModeNonSolid = VK_TRUE;
            m_impl->supports_wireframe = true;
        }
        if (supported.samplerAnisotropy) {
            features->get().samplerAnisotropy = VK_TRUE;
        }

        vsg::QueueSettings q_settings{
            vsg::QueueSetting{static_cast<int>(best_family), {1.0f}}};
        m_impl->device = vsg::Device::create(best_phys, q_settings, layers, dev_exts, features);
        m_impl->graphics_queue = m_impl->device->getQueue(best_family, 0);
        return true;
    } catch (const vsg::Exception& ex) {
        error_out = std::string("VSG init failed: ") + ex.message;
        return false;
    } catch (const std::exception& ex) {
        error_out = std::string("VSG init exception: ") + ex.what();
        return false;
    }
}

void VsgViewer::Shutdown()
{
    if (!m_impl) {
        return;
    }
    if (m_impl->device) {
        std::lock_guard<std::mutex> lk(m_impl->queue_mutex);
        vkDeviceWaitIdle(*m_impl->device);
    }
    m_impl->retired_targets.clear();
    m_impl->submit_task = nullptr;
    m_impl->command_graph = nullptr;
    m_impl->render_graph = nullptr;
    m_impl->cached_highlight_nodes.clear();
    m_impl->cached_normal_nodes.clear();
    m_impl->highlighted_indices.clear();
    m_impl->scene_root = nullptr;
    m_impl->grid_switch = nullptr;
    m_impl->grid_ubo_desc = nullptr;
    m_impl->grid_ubo = nullptr;
    m_impl->framebuffer = nullptr;
    m_impl->render_pass = nullptr;
    m_impl->color_image_view = nullptr;
    m_impl->color_image = nullptr;
    m_impl->depth_image_view = nullptr;
    m_impl->depth_image = nullptr;
    m_impl->camera = nullptr;
    m_impl->perspective = nullptr;
    m_impl->look_at = nullptr;
    m_impl->graphics_queue = nullptr;
    m_impl->device = nullptr;
    m_impl->physical_device = nullptr;
    m_impl->instance = nullptr;
}

VulkanDeviceHandles VsgViewer::DeviceHandles() const
{
    VulkanDeviceHandles h;
    if (m_impl->instance) {
        h.instance = static_cast<void*>(static_cast<VkInstance>(*m_impl->instance));
    }
    if (m_impl->physical_device) {
        h.physical_device = static_cast<void*>(static_cast<VkPhysicalDevice>(*m_impl->physical_device));
    }
    if (m_impl->device) {
        h.device = static_cast<void*>(static_cast<VkDevice>(*m_impl->device));
    }
    if (m_impl->graphics_queue) {
        h.graphics_queue = static_cast<void*>(static_cast<VkQueue>(*m_impl->graphics_queue));
    }
    h.graphics_queue_family = m_impl->queue_family;
    return h;
}

std::mutex& VsgViewer::QueueMutex() { return m_impl->queue_mutex; }

void VsgViewer::SetScene(std::vector<SolidMesh> solids, bool reset_camera)
{
    m_impl->solids = std::move(solids);
    m_impl->highlighted_indices.clear();
    m_impl->cached_normal_nodes.clear();
    m_impl->cached_highlight_nodes.clear();
    m_impl->base_nodes_dirty = true;
    m_impl->scene_bounds = {};
    for (const auto& s : m_impl->solids) {
        for (const auto& p : s.tri_verts) {
            m_impl->scene_bounds.Expand(p);
        }
    }
    m_impl->scene_dirty = true;
    m_impl->dirty = true;
    if (reset_camera) {
        FitAll();
    }
}

void VsgViewer::ClearScene()
{
    SetScene({}, true);
}

void VsgViewer::SetHighlightedIndices(std::vector<size_t> indices)
{
    std::sort(indices.begin(), indices.end());
    indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
    if (indices == m_impl->highlighted_indices) {
        return;
    }
    m_impl->highlighted_indices = std::move(indices);
    m_impl->scene_dirty = true;
    m_impl->dirty = true;
}

void VsgViewer::ClearHighlight()
{
    if (m_impl->highlighted_indices.empty()) {
        return;
    }
    m_impl->highlighted_indices.clear();
    m_impl->scene_dirty = true;
    m_impl->dirty = true;
}

void VsgViewer::Resize(int width, int height)
{
    if (width <= 0 || height <= 0) {
        return;
    }
    m_impl->wanted_width = width;
    m_impl->wanted_height = height;
}

void VsgViewer::ReleaseRetiredTargets()
{
    if (m_impl->retired_targets.empty()) {
        return;
    }
    if (m_impl->device) {
        std::lock_guard<std::mutex> lk(m_impl->queue_mutex);
        vkDeviceWaitIdle(*m_impl->device);
    }
    m_impl->retired_targets.clear();
}

bool VsgViewer::RenderIfNeeded(bool& image_view_changed)
{
    image_view_changed = false;
    if (!m_impl->device) {
        return false;
    }

    const bool need_resize = (m_impl->wanted_width != m_impl->width ||
                              m_impl->wanted_height != m_impl->height ||
                              !m_impl->framebuffer);
    if (!need_resize && !m_impl->scene_dirty && !m_impl->dirty) {
        return false;
    }

    if (need_resize) {
        if (!m_impl->RebuildOffscreenTarget(m_impl->wanted_width, m_impl->wanted_height)) {
            return false;
        }
        image_view_changed = true;
    } else if (m_impl->scene_dirty) {
        {
            std::lock_guard<std::mutex> lk(m_impl->queue_mutex);
            vkDeviceWaitIdle(*m_impl->device);
        }
        m_impl->CompileGraph();
    }

    m_impl->UpdateCameraMatrices();

    if (m_impl->submit_task) {
        {
            std::lock_guard<std::mutex> lk(m_impl->queue_mutex);
            m_impl->submit_task->advance();
            if (m_impl->submit_task->transferTask &&
                m_impl->submit_task->transferTask->containsDataToTransfer(
                    vsg::TransferTask::TRANSFER_ALL))
            {
                m_impl->submit_task->transferTask->transferData(
                    vsg::TransferTask::TRANSFER_ALL);
            }
            m_impl->submit_task->submit();
        }
        if (auto f = m_impl->submit_task->fence()) {
            f->wait(UINT64_MAX);
        }
    }

    m_impl->dirty = false;
    return true;
}

uint64_t VsgViewer::ColorImageViewHandle() const
{
    if (!m_impl->color_image_view || !m_impl->device) {
        return 0;
    }
    return reinterpret_cast<uint64_t>(m_impl->color_image_view->vk(m_impl->device->deviceID));
}

int VsgViewer::Width() const { return m_impl->width; }
int VsgViewer::Height() const { return m_impl->height; }

void VsgViewer::Orbit(float delta_x, float delta_y)
{
    vsg::dvec3 right, up, back;
    m_impl->GetCameraBasis(right, up, back);
    constexpr double kSens = 0.008;
    const Quat q_yaw = Quat::FromAxisAngle(up, -static_cast<double>(delta_x) * kSens);
    const Quat q_pitch = Quat::FromAxisAngle(right, -static_cast<double>(delta_y) * kSens);
    m_impl->orientation = (q_yaw * q_pitch * m_impl->orientation).Normalized();
    m_impl->dirty = true;
}

void VsgViewer::Pan(float delta_x, float delta_y)
{
    vsg::dvec3 right, up, back;
    m_impl->GetCameraBasis(right, up, back);
    const double h = static_cast<double>(std::max(1, m_impl->height));
    const double world_per_px =
        2.0 * m_impl->distance * std::tan(0.5 * Impl::kFovYDeg * kDegToRad) / h;
    m_impl->target -= right * (static_cast<double>(delta_x) * world_per_px);
    m_impl->target += up * (static_cast<double>(delta_y) * world_per_px);
    m_impl->dirty = true;
}

void VsgViewer::Zoom(float wheel_delta)
{
    const double factor = std::pow(0.88, static_cast<double>(wheel_delta));
    m_impl->distance = std::clamp(m_impl->distance * factor, 0.5, 500000.0);
    m_impl->dirty = true;
}

void VsgViewer::FitAll()
{
    if (!m_impl->scene_bounds.IsValid()) {
        m_impl->target = {0.0, 0.0, 0.0};
        m_impl->distance = 120.0;
    } else {
        m_impl->target = m_impl->scene_bounds.Center();
        const double radius = std::max(1.0, m_impl->scene_bounds.Diagonal() * 0.5);
        m_impl->distance = radius * 2.6;
    }
    m_impl->dirty = true;
}

void VsgViewer::SetViewPreset(ViewPreset preset)
{
    switch (preset) {
    case ViewPreset::Isometric:
        m_impl->orientation = IsoOrientation();
        break;
    case ViewPreset::Front:
        m_impl->orientation = Quat::FromAxisAngle({1.0, 0.0, 0.0}, 90.0 * kDegToRad);
        break;
    case ViewPreset::Top:
        m_impl->orientation = {};
        break;
    case ViewPreset::Right:
        m_impl->orientation =
            (Quat::FromAxisAngle({0.0, 0.0, 1.0}, 90.0 * kDegToRad) *
             Quat::FromAxisAngle({1.0, 0.0, 0.0}, 90.0 * kDegToRad))
                .Normalized();
        break;
    }
    m_impl->dirty = true;
}

void VsgViewer::SetWireframe(bool enabled)
{
    if (m_impl->wireframe == enabled) {
        return;
    }
    m_impl->wireframe = enabled;
    m_impl->base_nodes_dirty = true;
    m_impl->scene_dirty = true;
    m_impl->dirty = true;
}

bool VsgViewer::Wireframe() const { return m_impl->wireframe; }

void VsgViewer::SetShowGrid(bool enabled)
{
    m_impl->show_grid = enabled;
    if (m_impl->grid_switch && !m_impl->grid_switch->children.empty()) {
        m_impl->grid_switch->children[0].mask = enabled ? vsg::MASK_ALL : vsg::MASK_OFF;
    }
    m_impl->dirty = true;
}

bool VsgViewer::ShowGrid() const { return m_impl->show_grid; }

void VsgViewer::SetDarkTheme(bool dark)
{
    if (m_impl->dark_theme == dark) {
        return;
    }
    m_impl->dark_theme = dark;
    m_impl->base_nodes_dirty = true;
    m_impl->scene_dirty = true;
    m_impl->dirty = true;
}

bool VsgViewer::DarkTheme() const { return m_impl->dark_theme; }

} // namespace smlib_step_viewer
