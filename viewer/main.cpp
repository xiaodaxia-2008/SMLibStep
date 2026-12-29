// SPDX-License-Identifier: Apache-2.0
#include "vsg_viewer.hpp"

#include <Raven.h>
#include <smlib_step/smlib_step.h>

#include <SmApiBrep.h>
#include <SmApiGeneral.h>
#include <SmApiHeal.h>
#include <SmBrep.h>
#include <SmCurve.h>
#include <SmEdgeuse.h>
#include <SmFaceuse.h>
#include <SmLoopuse.h>
#include <SmPoly.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{

using smlib_step_viewer::SolidMesh;
using smlib_step_viewer::ViewPreset;
using smlib_step_viewer::VsgViewer;

constexpr const char kMainWindowXml[] = R"xml(
<Window Title="SMLibStep Viewer" Width="1280" Height="800" MinWidth="720" MinHeight="480">
  <VBox>
    <HBox Spacing="6" Slot.Padding="8,6,8,6">
      <Button Name="btn_open" Text="打开 STEP" />
      <Button Name="btn_clear" Text="清空" />
      <Separator Orientation="Vertical" Width="1" Height="18" Slot.VAlign="Center" />
      <Button Name="btn_iso" Text="等轴测" />
      <Button Name="btn_front" Text="前视" />
      <Button Name="btn_top" Text="顶视" />
      <Button Name="btn_right" Text="右视" />
      <Button Name="btn_fit" Text="适配" />
      <Separator Orientation="Vertical" Width="1" Height="18" Slot.VAlign="Center" />
      <Button Name="btn_wire" Text="线框" />
      <Button Name="btn_grid" Text="网格" />
      <Button Name="btn_theme" Text="主题" />
      <Separator Orientation="Vertical" Width="1" Height="18" Slot.VAlign="Center" />
      <Button Name="btn_lang" Text="English" />
    </HBox>
    <Separator />
    <HBox Slot.Fill="1">
      <VBox Width="260" Spacing="6" Slot.Padding="8,8,6,8">
        <Label Name="tree_title_label" Text="模型树" TextSize="13" />
        <TreeView Name="model_tree" Slot.Fill="1" />
        <Separator />
        <Label Name="node_info_label" Text="未选择节点" Wrap="true" Opacity="0.78" TextSize="11" />
      </VBox>
      <Separator Orientation="Vertical" Width="1" />
      <Viewport Name="viewport3d" Slot.Fill="1" />
    </HBox>
    <Separator />
    <HBox Spacing="12" Slot.Padding="10,4,10,4">
      <Label Name="status_label" Text="就绪 — 点击“打开 STEP”或拖动鼠标旋转/平移/缩放" Slot.Fill="1" />
      <Label Name="stats_label" Text="实体: 0  壳: 0  面: 0  三角面: 0  自由曲线: 0  自由点: 0" Opacity="0.82" />
    </HBox>
  </VBox>
</Window>
)xml";

const std::array<vsg::vec4, 6> kCadPalette = {{
    {0.32f, 0.58f, 0.84f, 1.0f}, // CAD blue
    {0.72f, 0.76f, 0.80f, 1.0f}, // aluminum
    {0.85f, 0.56f, 0.28f, 1.0f}, // amber
    {0.38f, 0.72f, 0.56f, 1.0f}, // emerald
    {0.68f, 0.48f, 0.78f, 1.0f}, // violet
    {0.82f, 0.40f, 0.42f, 1.0f}  // coral
}};

enum class Language
{
    ZhCN,
    EnUS
};

struct TreeNodeInfo
{
    std::string label_zh;
    std::string label_en;
    std::string detail_zh;
    std::string detail_en;
    std::vector<size_t> solid_indices;
};

struct LastLoadStats
{
    bool loaded = false;
    std::string filename;
    double import_ms = 0.0;
    double tess_ms = 0.0;
    size_t warnings = 0;
    size_t brep_count = 0;
    size_t solid_count = 0;
    size_t shell_count = 0;
    size_t faces = 0;
    size_t tris = 0;
    size_t free_curves = 0;
    size_t free_points = 0;
    size_t entity_count = 0;
};

struct AppState
{
    VsgViewer vsg;
    Language lang = Language::ZhCN;
    bool scene_cleared = false;
    LastLoadStats last_stats;

    Rid window = R_INVALID_ID;
    Rid viewport_widget = R_INVALID_ID;
    Rid viewport_texture = R_INVALID_ID;
    Rid model_tree = R_INVALID_ID;
    Rid tree_title_label = R_INVALID_ID;
    Rid node_info_label = R_INVALID_ID;
    Rid status_label = R_INVALID_ID;
    Rid stats_label = R_INVALID_ID;

    Rid btn_open = R_INVALID_ID;
    Rid btn_clear = R_INVALID_ID;
    Rid btn_iso = R_INVALID_ID;
    Rid btn_front = R_INVALID_ID;
    Rid btn_top = R_INVALID_ID;
    Rid btn_right = R_INVALID_ID;
    Rid btn_fit = R_INVALID_ID;
    Rid btn_wire = R_INVALID_ID;
    Rid btn_grid = R_INVALID_ID;
    Rid btn_theme = R_INVALID_ID;
    Rid btn_lang = R_INVALID_ID;

    std::vector<SmBrep*> breps;
    std::vector<smlib_step::FreeCurve> free_curves;
    std::vector<Rid> tree_node_order;
    std::unordered_map<Rid, TreeNodeInfo> tree_nodes;

    bool dragging = false;
    int drag_button = 0; // 0=left(orbit), 1=right/middle(pan)
    float last_x = 0.0f;
    float last_y = 0.0f;
};

AppState& App()
{
    static AppState s;
    return s;
}

const char* Tr(const char* zh, const char* en)
{
    return (App().lang == Language::ZhCN) ? zh : en;
}

void SetButtonText(Rid button, const char* text)
{
    if (button != R_INVALID_ID) {
        Rbutton_set_text(button, text);
    }
}

void SetStatus(const std::string& msg)
{
    auto& a = App();
    if (a.status_label != R_INVALID_ID) {
        Rlabel_set_text(a.status_label, msg.c_str());
    }
}

void SetStats(const std::string& msg)
{
    auto& a = App();
    if (a.stats_label != R_INVALID_ID) {
        Rlabel_set_text(a.stats_label, msg.c_str());
    }
}

void SetNodeInfo(const std::string& msg)
{
    auto& a = App();
    if (a.node_info_label != R_INVALID_ID) {
        Rlabel_set_text(a.node_info_label, msg.c_str());
    }
}

std::string FormatStatusText(const LastLoadStats& s)
{
    if (!s.loaded) {
        if (App().scene_cleared) {
            return Tr("已清空场景", "Scene cleared");
        }
        return Tr("就绪 — 点击“打开 STEP”或拖动鼠标旋转/平移/缩放",
                  "Ready — Click \"Open STEP\" or drag to orbit/pan/zoom");
    }
    char buf[512];
    if (App().lang == Language::ZhCN) {
        std::snprintf(buf, sizeof(buf),
                      "%s  |  导入: %.1f ms  网格: %.1f ms  警告: %zu",
                      s.filename.c_str(), s.import_ms, s.tess_ms, s.warnings);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "%s  |  Import: %.1f ms  Tess: %.1f ms  Warnings: %zu",
                      s.filename.c_str(), s.import_ms, s.tess_ms, s.warnings);
    }
    return buf;
}

std::string FormatStatsText(const LastLoadStats& s)
{
    if (!s.loaded) {
        return Tr("实体: 0  壳: 0  面: 0  三角面: 0  自由曲线: 0  自由点: 0",
                  "Solids: 0  Shells: 0  Faces: 0  Triangles: 0  Free Curves: 0  Free Points: 0");
    }
    char buf[512];
    if (App().lang == Language::ZhCN) {
        std::snprintf(buf, sizeof(buf),
                      "BRep: %zu (实体:%zu 壳:%zu)  |  面: %zu  |  三角面: %zu  |  自由曲线: %zu  |  自由点: %zu  |  STEP实体: %zu",
                      s.brep_count, s.solid_count, s.shell_count,
                      s.faces, s.tris, s.free_curves, s.free_points, s.entity_count);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "B-Rep: %zu (Solids:%zu Shells:%zu)  |  Faces: %zu  |  Tris: %zu  |  Free Curves: %zu  |  Free Points: %zu  |  STEP Entities: %zu",
                      s.brep_count, s.solid_count, s.shell_count,
                      s.faces, s.tris, s.free_curves, s.free_points, s.entity_count);
    }
    return buf;
}

void UpdateNodeInfoLabel(Rid item)
{
    auto& a = App();
    if (item == R_INVALID_ID) {
        SetNodeInfo(Tr("未选择节点", "No node selected"));
        return;
    }
    const auto it = a.tree_nodes.find(item);
    if (it != a.tree_nodes.end()) {
        const auto& info = it->second;
        SetNodeInfo(a.lang == Language::ZhCN ? info.detail_zh : info.detail_en);
    } else if (const char* txt = Rtree_item_get_text(item)) {
        SetNodeInfo(txt);
    }
}

void ApplyLanguage()
{
    auto& a = App();
    SetButtonText(a.btn_open, Tr("打开 STEP", "Open STEP"));
    SetButtonText(a.btn_clear, Tr("清空", "Clear"));
    SetButtonText(a.btn_iso, Tr("等轴测", "Iso"));
    SetButtonText(a.btn_front, Tr("前视", "Front"));
    SetButtonText(a.btn_top, Tr("顶视", "Top"));
    SetButtonText(a.btn_right, Tr("右视", "Right"));
    SetButtonText(a.btn_fit, Tr("适配", "Fit"));
    SetButtonText(a.btn_wire, Tr("线框", "Wireframe"));
    SetButtonText(a.btn_grid, Tr("网格", "Grid"));
    SetButtonText(a.btn_theme, Tr("主题", "Theme"));
    SetButtonText(a.btn_lang, (a.lang == Language::ZhCN) ? "English" : "中文");

    if (a.tree_title_label != R_INVALID_ID) {
        Rlabel_set_text(a.tree_title_label, Tr("模型树", "Model Tree"));
    }
    for (const Rid id : a.tree_node_order) {
        const auto it = a.tree_nodes.find(id);
        if (it != a.tree_nodes.end()) {
            const auto& text = (a.lang == Language::ZhCN) ? it->second.label_zh : it->second.label_en;
            Rtree_item_set_text(id, text.c_str());
        }
    }
    const Rid selected = (a.model_tree != R_INVALID_ID) ? Rtree_view_get_selected_item(a.model_tree) : R_INVALID_ID;
    UpdateNodeInfoLabel(selected);
    SetStatus(FormatStatusText(a.last_stats));
    SetStats(FormatStatsText(a.last_stats));
}

void ClearModelTree()
{
    auto& a = App();
    a.tree_node_order.clear();
    a.tree_nodes.clear();
    if (a.model_tree != R_INVALID_ID) {
        Rtree_view_clear_items(a.model_tree);
    }
    if (a.window != R_INVALID_ID) {
        a.vsg.ClearHighlight();
    }
    SetNodeInfo(Tr("未选择节点", "No node selected"));
}

void OnTreeSelectionChanged(Rid, Rid item, void*)
{
    auto& a = App();
    UpdateNodeInfoLabel(item);
    if (item == R_INVALID_ID) {
        a.vsg.ClearHighlight();
    } else if (const auto it = a.tree_nodes.find(item); it != a.tree_nodes.end() && !it->second.solid_indices.empty()) {
        a.vsg.SetHighlightedIndices(it->second.solid_indices);
    } else {
        a.vsg.ClearHighlight();
    }
    if (a.viewport_widget != R_INVALID_ID) {
        Rwidget_invalidate(a.viewport_widget);
    }
}

void ClearBreps()
{
    auto& a = App();
    for (SmBrep* b : a.breps) {
        delete b;
    }
    a.breps.clear();
    for (auto& fc : a.free_curves) {
        delete fc.curve;
    }
    a.free_curves.clear();
    ClearModelTree();
}

void QueueLockCb(void* user)
{
    static_cast<std::mutex*>(user)->lock();
}

void QueueUnlockCb(void* user)
{
    static_cast<std::mutex*>(user)->unlock();
}

void RavenErrorCb(RError code, RSeverity, const char* detail)
{
    std::fprintf(stderr, "[Raven error %d] %s\n", static_cast<int>(code), detail ? detail : "");
}

vsg::vec3 SafeNormalize(const vsg::vec3& v, const vsg::vec3& fallback)
{
    const float len = vsg::length(v);
    if (len > 1e-8f) {
        return v / len;
    }
    return fallback;
}

vsg::vec3 PolyVertexNormal(SmPolyVertex* pv, const SmFace* orig_face, const vsg::vec3& fallback)
{
    if (!pv) {
        return fallback;
    }
    const auto& normals = pv->GetNormalsRef();
    const auto& faces = pv->GetFacesRef();
    if (orig_face) {
        for (ULONG i = 0; i < faces.GetSize() && i < normals.GetSize(); ++i) {
            if (faces[i] == static_cast<const SmTopology*>(orig_face)) {
                const SmVector3d& n = normals[i];
                return SafeNormalize(vsg::vec3(static_cast<float>(n.x), static_cast<float>(n.y),
                                               static_cast<float>(n.z)),
                                     fallback);
            }
        }
    }
    if (normals.GetSize() > 0) {
        vsg::vec3 sum(0.0f, 0.0f, 0.0f);
        for (ULONG i = 0; i < normals.GetSize(); ++i) {
            sum += vsg::vec3(static_cast<float>(normals[i].x), static_cast<float>(normals[i].y),
                             static_cast<float>(normals[i].z));
        }
        return SafeNormalize(sum, fallback);
    }
    return fallback;
}

SolidMesh TessellateBrep(SmBrep* brep,
                         const smlib_step::BodyAppearance* appearance,
                         const vsg::vec4& fallback_color,
                         size_t& out_faces,
                         size_t& out_tris)
{
    SolidMesh mesh;
    const vsg::vec4 body_color =
        (appearance && appearance->color.valid)
            ? vsg::vec4(appearance->color.r, appearance->color.g, appearance->color.b, appearance->color.a)
            : fallback_color;
    mesh.color = body_color;
    out_faces = 0;
    out_tris = 0;
    if (!brep) {
        return mesh;
    }

    // Build SmFace* -> resolved color & open-shell flip maps
    std::unordered_map<const SmFace*, vsg::vec4> face_color_map;
    std::unordered_map<const SmFace*, bool> face_flip_map;
    bool has_per_face_override = false;
    if (appearance && (!appearance->face_colors.empty() || !appearance->face_flipped.empty())) {
        SmTArray<SmFace*> bfaces;
        brep->GetFaces(bfaces);
        for (ULONG i = 0; i < bfaces.GetSize(); ++i) {
            if (i < appearance->face_colors.size()) {
                const auto& fc = appearance->face_colors[i];
                if (fc.valid) {
                    face_color_map[bfaces[i]] = vsg::vec4(fc.r, fc.g, fc.b, fc.a);
                    has_per_face_override = true;
                }
            }
            if (i < appearance->face_flipped.size() && appearance->face_flipped[i]) {
                face_flip_map[bfaces[i]] = true;
            }
        }
    }

    SmTessellationParams params;
    params.dCurveAngleTolDeg = 12.0;
    params.dSurfaceAngleTolDeg = 12.0;
    SmPolyBrep* poly = nullptr;
    SmTArray<SmTessellationFailure> failures;
    const SmApiStatus st = SmApiTessellate(brep, poly, params, TRUE, &failures, nullptr);
    (void)st;
    // Lazy recovery pipeline only for faces that failed tessellation:
    //   1) SplitAtSeam for crossed/missing seams
    //   2) SmApiHealBrep
    //   3) Post-heal SplitAtSeam retry
    //   4) Promote any non-outer loop containing a seam edge to outer (list head)
    if (failures.GetSize() > 0) {
        auto is_seam_dir = [](SmSurfParamType p) {
            return p == SM_SP_U || p == SM_SP_V || p == SM_SP_BOTH;
        };
        auto retess = [&]() {
            if (poly) {
                poly->SetOKBackPtrs(FALSE);
                delete poly;
                poly = nullptr;
            }
            failures.RemoveAll();
            SmApiTessellate(brep, poly, params, TRUE, &failures, nullptr);
        };
        auto split_failed_seams = [&]() -> bool {
            SmTArray<SmFace*> bfaces;
            brep->GetFaces(bfaces);
            bool did_split = false;
            SmTemporaryChangeValue<SmBoolean> editing(brep->m_bEditingEnabled, TRUE);
            for (ULONG fi = 0; fi < failures.GetSize(); ++fi) {
                const ULONG fidx = failures[fi].lFaceIndex;
                SmFace* ff = (fidx < bfaces.GetSize()) ? bfaces[fidx] : nullptr;
                if (!ff) continue;
                SmCurveClassification cu, cv;
                SmSurfParamType crossed = SM_SP_NEITHER, missing = SM_SP_NEITHER, near = SM_SP_NEITHER;
                ff->HasSeamProblem(cu, cv, crossed, missing, near, FALSE);
                if (is_seam_dir(crossed) || is_seam_dir(missing)) {
                    if (ff->SplitAtSeam(cu, cv, crossed, missing, near) == SM_SUCCESS) {
                        did_split = true;
                    }
                }
            }
            return did_split;
        };
        auto promote_seam_outer = [](SmFaceuse* fu) -> bool {
            if (!fu) return false;
            SmTArray<SmLoopuse*> lus;
            fu->GetLoopuses(lus);
            auto lu_has_seam = [](SmLoopuse* lu) -> bool {
                SmTArray<SmEdgeuse*> eus;
                lu->GetEdgeuses(eus);
                std::unordered_map<const SmEdge*, int> cnt;
                for (ULONG ei = 0; ei < eus.GetSize(); ++ei) {
                    if (const SmEdge* e = eus[ei]->GetEdge()) {
                        if (++cnt[e] > 1) return true;
                    }
                }
                return false;
            };
            if (lus.GetSize() < 2 || lu_has_seam(lus[0])) return false;
            for (ULONG li = 1; li < lus.GetSize(); ++li) {
                if (lu_has_seam(lus[li])) {
                    fu->SetList(lus[li]);
                    return true;
                }
            }
            return false;
        };

        if (split_failed_seams()) {
            retess();
        }
        if (failures.GetSize() > 0) {
            SmApiHealBrep(brep);
            retess();
        }
        if (failures.GetSize() > 0 && split_failed_seams()) {
            retess();
        }
        if (failures.GetSize() > 0) {
            SmTArray<SmFace*> bfaces;
            brep->GetFaces(bfaces);
            bool did_promote = false;
            for (ULONG fi = 0; fi < failures.GetSize(); ++fi) {
                const ULONG fidx = failures[fi].lFaceIndex;
                SmFace* ff = (fidx < bfaces.GetSize()) ? bfaces[fidx] : nullptr;
                if (!ff) continue;
                SmFaceuse* fu = ff->GetUpwardFaceuse();
                if (promote_seam_outer(fu)) did_promote = true;
                if (fu && fu->GetMate() && promote_seam_outer(fu->GetMate())) did_promote = true;
            }
            if (did_promote) {
                retess();
            }
        }
    }
    if (!poly) {
        return mesh;
    }

    SmTArray<SmPolyFace*> pfaces;
    poly->GetPolyFaces(pfaces);
    out_faces = static_cast<size_t>(pfaces.GetSize());

    mesh.tri_verts.reserve(out_faces * 3);
    mesh.tri_normals.reserve(out_faces * 3);
    if (has_per_face_override) {
        mesh.tri_colors.reserve(out_faces * 3);
    }

    size_t tri_count = 0;
    for (ULONG fi = 0; fi < pfaces.GetSize(); ++fi) {
        SmPolyFace* pf = pfaces[fi];
        if (!pf) {
            continue;
        }
        SmPolyLoop* outer = pf->GetOuterPolyLoop();
        if (!outer) {
            continue;
        }
        SmTArray<SmPolyEdge*> pedges;
        outer->GetPolyEdges(pedges);
        if (pedges.GetSize() < 3) {
            continue;
        }
        std::vector<SmPolyVertex*> pverts;
        pverts.reserve(pedges.GetSize());
        for (ULONG ei = 0; ei < pedges.GetSize(); ++ei) {
            if (pedges[ei] && pedges[ei]->GetStartPolyVertex()) {
                pverts.push_back(pedges[ei]->GetStartPolyVertex());
            }
        }
        if (pverts.size() < 3) {
            continue;
        }

        const SmFace* orig_face = pf->GetOriginalFace();
        vsg::vec4 fcolor = body_color;
        if (has_per_face_override && orig_face) {
            const auto it = face_color_map.find(orig_face);
            if (it != face_color_map.end()) {
                fcolor = it->second;
            }
        }
        bool flip_face = false;
        if (!face_flip_map.empty() && orig_face) {
            const auto it = face_flip_map.find(orig_face);
            if (it != face_flip_map.end()) {
                flip_face = it->second;
            }
        }

        const SmVector3d pfn_raw = pf->GetNormal(TRUE, FALSE);
        const vsg::vec3 pf_norm(static_cast<float>(pfn_raw.x), static_cast<float>(pfn_raw.y),
                                static_cast<float>(pfn_raw.z));

        SmPolyVertex* v0 = pverts[0];
        if (!v0) {
            continue;
        }
        const SmPoint3d p0 = v0->GetPoint();
        const vsg::vec3 vp0(static_cast<float>(p0[0]), static_cast<float>(p0[1]),
                            static_cast<float>(p0[2]));

        for (size_t k = 1; k + 1 < pverts.size(); ++k) {
            SmPolyVertex* v1 = pverts[k];
            SmPolyVertex* v2 = pverts[k + 1];
            if (!v1 || !v2) {
                continue;
            }
            const SmPoint3d p1 = v1->GetPoint();
            const SmPoint3d p2 = v2->GetPoint();
            const vsg::vec3 vp1(static_cast<float>(p1[0]), static_cast<float>(p1[1]),
                                static_cast<float>(p1[2]));
            const vsg::vec3 vp2(static_cast<float>(p2[0]), static_cast<float>(p2[1]),
                                static_cast<float>(p2[2]));

            const vsg::vec3 cr = vsg::cross(vp1 - vp0, vp2 - vp0);
            const float len = vsg::length(cr);
            if (len < 1e-10f) {
                continue;
            }
            const vsg::vec3 tri_n = SafeNormalize(pf_norm, cr / len);

            const vsg::vec3 n0 = PolyVertexNormal(v0, orig_face, tri_n);
            const vsg::vec3 n1 = PolyVertexNormal(v1, orig_face, tri_n);
            const vsg::vec3 n2 = PolyVertexNormal(v2, orig_face, tri_n);

            if (flip_face) {
                mesh.tri_verts.push_back(vp0);
                mesh.tri_verts.push_back(vp2);
                mesh.tri_verts.push_back(vp1);
                mesh.tri_normals.push_back(-n0);
                mesh.tri_normals.push_back(-n2);
                mesh.tri_normals.push_back(-n1);
            } else {
                mesh.tri_verts.push_back(vp0);
                mesh.tri_verts.push_back(vp1);
                mesh.tri_verts.push_back(vp2);
                mesh.tri_normals.push_back(n0);
                mesh.tri_normals.push_back(n1);
                mesh.tri_normals.push_back(n2);
            }
            if (has_per_face_override) {
                mesh.tri_colors.push_back(fcolor);
                mesh.tri_colors.push_back(fcolor);
                mesh.tri_colors.push_back(fcolor);
            }
            ++tri_count;
        }
    }

    out_tris = tri_count;
    poly->SetOKBackPtrs(FALSE);
    delete poly;

    // Extract B-Rep boundary polylines for crisp CAD edge rendering
    SmTArray<SmPoint3d> b_pts;
    SmTArray<ULONG> b_counts;
    SmTArray<SmEdge*> b_edges;
    SmApiTessellateBoundaries(brep, 5.0, b_pts, b_counts, b_edges);
    ULONG offset = 0;
    for (ULONG ci = 0; ci < b_counts.GetSize(); ++ci) {
        const ULONG cnt = b_counts[ci];
        for (ULONG j = 0; j + 1 < cnt && offset + j + 1 < b_pts.GetSize(); ++j) {
            const SmPoint3d& a = b_pts[offset + j];
            const SmPoint3d& b = b_pts[offset + j + 1];
            mesh.edge_verts.emplace_back(static_cast<float>(a[0]), static_cast<float>(a[1]),
                                         static_cast<float>(a[2]));
            mesh.edge_verts.emplace_back(static_cast<float>(b[0]), static_cast<float>(b[1]),
                                         static_cast<float>(b[2]));
        }
        offset += cnt;
    }

    return mesh;
}

void LoadStepPath(const std::filesystem::path& path)
{
    auto& a = App();
    const auto t0 = std::chrono::steady_clock::now();

    static SmContext* s_ctx = []() {
        SmApiCreateContext();
        return SmApiGetOrCreateContext();
    }();
    smlib_step::ImportOptions opts;
    opts.target_unit = smlib_step::LengthUnit::Millimetre;
    opts.heal = true;
    opts.rebuild_uv_trim_curves = true;
    smlib_step::ImportResult res = smlib_step::ReadStepFile(path, opts, s_ctx);
    const auto t1 = std::chrono::steady_clock::now();

    if (!res.ok) {
        SetStatus(std::string(Tr("导入失败: ", "Import failed: ")) + res.error);
        return;
    }

    ClearBreps();
    a.scene_cleared = false;
    a.breps = std::move(res.breps);
    a.free_curves = std::move(res.free_curves);

    std::vector<SolidMesh> solids;
    solids.reserve(a.breps.size() + 4);
    std::vector<size_t> brep_faces(a.breps.size(), 0);
    std::vector<size_t> brep_tris(a.breps.size(), 0);
    size_t total_faces = 0;
    size_t total_tris = 0;
    vsg::vec3 bb_min(1e30f, 1e30f, 1e30f);
    vsg::vec3 bb_max(-1e30f, -1e30f, -1e30f);
    auto expand_bb = [&](const vsg::vec3& p) {
        bb_min.x = std::min(bb_min.x, p.x); bb_min.y = std::min(bb_min.y, p.y); bb_min.z = std::min(bb_min.z, p.z);
        bb_max.x = std::max(bb_max.x, p.x); bb_max.y = std::max(bb_max.y, p.y); bb_max.z = std::max(bb_max.z, p.z);
    };
    for (size_t i = 0; i < a.breps.size(); ++i) {
        size_t nf = 0;
        size_t nt = 0;
        const smlib_step::BodyAppearance* app =
            (i < res.appearances.size()) ? &res.appearances[i] : nullptr;
        SolidMesh sm = TessellateBrep(a.breps[i], app, kCadPalette[i % kCadPalette.size()], nf, nt);
        for (const auto& v : sm.tri_verts) expand_bb(v);
        solids.push_back(std::move(sm));
        brep_faces[i] = nf;
        brep_tris[i] = nt;
        total_faces += nf;
        total_tris += nt;
    }

    // Group free curves by group_name / product_name so each group can be highlighted independently
    std::unordered_map<std::string, std::vector<size_t>> cgroups;
    std::vector<std::string> gorder;
    std::unordered_map<std::string, size_t> curve_group_solid_idx;
    std::vector<size_t> all_curve_solid_indices;
    size_t free_points_solid_idx = static_cast<size_t>(-1);

    if (!a.free_curves.empty() || !res.free_points.empty()) {
        // Uniform fallback color for free curves without an explicit STEP COLOUR_RGB
        // (cyan-blue for strong contrast against dark bg, grey/purple faces, and yellow selection highlight)
        static const vsg::vec4 kDefaultWireColor(0.22f, 0.78f, 0.95f, 1.0f);
        for (size_t i = 0; i < a.free_curves.size(); ++i) {
            const auto& fc = a.free_curves[i];
            const std::string key = !fc.group_name.empty()
                                        ? fc.group_name
                                        : fc.product_name;
            if (cgroups.find(key) == cgroups.end()) gorder.push_back(key);
            cgroups[key].push_back(i);
        }
        for (size_t gi = 0; gi < gorder.size(); ++gi) {
            const std::string& key = gorder[gi];
            const auto& idxs = cgroups[key];
            SolidMesh group_mesh;
            const vsg::vec4 default_col = kDefaultWireColor;
            for (const size_t ci : idxs) {
                const auto& fc = a.free_curves[ci];
                if (!fc.curve) continue;
                const vsg::vec4 col = fc.color.valid
                                          ? vsg::vec4(fc.color.r, fc.color.g, fc.color.b, fc.color.a)
                                          : default_col;
                const SmExtent1d ivl = fc.curve->GetNaturalInterval();
                const double t0_c = ivl.GetMin();
                const double t1_c = ivl.GetMax();
                if (!(t1_c > t0_c)) continue;
                const int segs = (fc.curve->GetType() == SmLine_TYPE) ? 1 : 64;
                SmPoint3d prev;
                bool has_prev = false;
                for (int s = 0; s <= segs; ++s) {
                    const double t = t0_c + (t1_c - t0_c) * (static_cast<double>(s) / static_cast<double>(segs));
                    SmPoint3d pt;
                    if (fc.curve->EvaluatePoint(t, pt) != SM_SUCCESS) continue;
                    if (has_prev) {
                        const vsg::vec3 va(static_cast<float>(prev.x), static_cast<float>(prev.y), static_cast<float>(prev.z));
                        const vsg::vec3 vb(static_cast<float>(pt.x), static_cast<float>(pt.y), static_cast<float>(pt.z));
                        group_mesh.edge_verts.push_back(va);
                        group_mesh.edge_verts.push_back(vb);
                        group_mesh.edge_colors.push_back(col);
                        group_mesh.edge_colors.push_back(col);
                        expand_bb(va);
                        expand_bb(vb);
                    }
                    prev = pt;
                    has_prev = true;
                }
            }
            if (!group_mesh.edge_verts.empty()) {
                const size_t sidx = solids.size();
                solids.push_back(std::move(group_mesh));
                curve_group_solid_idx[key] = sidx;
                all_curve_solid_indices.push_back(sidx);
            }
        }
        if (!res.free_points.empty()) {
            for (const auto& fp : res.free_points) {
                expand_bb(vsg::vec3(static_cast<float>(fp.position[0]),
                                    static_cast<float>(fp.position[1]),
                                    static_cast<float>(fp.position[2])));
            }
            const float diag = (bb_min.x <= bb_max.x) ? vsg::length(bb_max - bb_min) : 100.0f;
            const float cross_r = std::clamp(diag * 0.009f, 1.5f, 30.0f);
            SolidMesh pts_mesh;
            for (const auto& fp : res.free_points) {
                const vsg::vec3 p(static_cast<float>(fp.position[0]),
                                  static_cast<float>(fp.position[1]),
                                  static_cast<float>(fp.position[2]));
                const vsg::vec4 col = fp.color.valid
                                          ? vsg::vec4(fp.color.r, fp.color.g, fp.color.b, fp.color.a)
                                          : vsg::vec4(0.20f, 0.85f, 1.0f, 1.0f);
                const std::array<vsg::vec3, 3> axes = {{ {cross_r, 0, 0}, {0, cross_r, 0}, {0, 0, cross_r} }};
                for (const auto& ax : axes) {
                    pts_mesh.edge_verts.push_back(p - ax);
                    pts_mesh.edge_verts.push_back(p + ax);
                    pts_mesh.edge_colors.push_back(col);
                    pts_mesh.edge_colors.push_back(col);
                }
            }
            if (!pts_mesh.edge_verts.empty()) {
                free_points_solid_idx = solids.size();
                solids.push_back(std::move(pts_mesh));
            }
        }
    }
    const auto t2 = std::chrono::steady_clock::now();

    a.vsg.SetScene(std::move(solids), true);
    if (a.viewport_widget != R_INVALID_ID) {
        Rwidget_invalidate(a.viewport_widget);
    }

    const std::string fname = path.filename().string();

    // Populate left-side model tree with imported STEP nodes
    if (a.model_tree != R_INVALID_ID) {
        ClearModelTree();
        auto add_node = [&](Rid parent, TreeNodeInfo info) -> Rid {
            const char* initial_text = (a.lang == Language::ZhCN) ? info.label_zh.c_str() : info.label_en.c_str();
            const Rid item = Rtree_view_add_item(a.model_tree, parent, initial_text);
            if (item != R_INVALID_ID) {
                a.tree_node_order.push_back(item);
                a.tree_nodes[item] = std::move(info);
            }
            return item;
        };

        char detail_zh[512];
        char detail_en[512];
        std::snprintf(detail_zh, sizeof(detail_zh),
                      "%s\nBRep: %zu (实体:%zu, 壳:%zu)\n面: %zu  三角面: %zu\nSTEP 实体: %zu  警告: %zu",
                      fname.c_str(), a.breps.size(), res.solid_count, res.shell_count,
                      total_faces, total_tris, res.entity_count, res.warnings.size());
        std::snprintf(detail_en, sizeof(detail_en),
                      "%s\nB-Rep: %zu (Solids:%zu, Shells:%zu)\nFaces: %zu  Triangles: %zu\nSTEP Entities: %zu  Warnings: %zu",
                      fname.c_str(), a.breps.size(), res.solid_count, res.shell_count,
                      total_faces, total_tris, res.entity_count, res.warnings.size());
        const Rid root = add_node(R_INVALID_ID, {fname, fname, detail_zh, detail_en, {}});
        Rtree_item_set_expanded(root, R_TRUE);

        if (!a.breps.empty()) {
            std::unordered_set<std::string> unique_products;
            for (size_t i = 0; i < a.breps.size(); ++i) {
                if (i < res.appearances.size() && !res.appearances[i].product_name.empty()) {
                    unique_products.insert(res.appearances[i].product_name);
                }
            }
            const bool group_by_product = (unique_products.size() > 1);
            std::vector<size_t> all_brep_indices;
            all_brep_indices.reserve(a.breps.size());
            for (size_t i = 0; i < a.breps.size(); ++i) {
                all_brep_indices.push_back(i);
            }

            std::unordered_map<std::string, Rid> product_nodes;
            std::unordered_map<std::string, std::vector<size_t>> product_indices;
            Rid bodies_parent = root;
            if (!group_by_product) {
                char hdr_zh[128];
                char hdr_en[128];
                std::snprintf(hdr_zh, sizeof(hdr_zh), "BRep 几何 (%zu)", a.breps.size());
                std::snprintf(hdr_en, sizeof(hdr_en), "B-Rep Geometry (%zu)", a.breps.size());
                std::snprintf(detail_zh, sizeof(detail_zh),
                              "实体: %zu  壳: %zu\n面: %zu  三角面: %zu",
                              res.solid_count, res.shell_count, total_faces, total_tris);
                std::snprintf(detail_en, sizeof(detail_en),
                              "Solids: %zu  Shells: %zu\nFaces: %zu  Triangles: %zu",
                              res.solid_count, res.shell_count, total_faces, total_tris);
                bodies_parent = add_node(root, {hdr_zh, hdr_en, detail_zh, detail_en, all_brep_indices});
                Rtree_item_set_expanded(bodies_parent, R_TRUE);
            }
            for (size_t i = 0; i < a.breps.size(); ++i) {
                const smlib_step::BodyAppearance* app =
                    (i < res.appearances.size()) ? &res.appearances[i] : nullptr;
                const bool has_prod = (app && !app->product_name.empty());
                const std::string prod_zh = has_prod ? app->product_name : "未命名产品";
                const std::string prod_en = has_prod ? app->product_name : "Unnamed Product";
                Rid parent = bodies_parent;
                if (group_by_product) {
                    auto it = product_nodes.find(prod_en);
                    if (it == product_nodes.end()) {
                        const Rid pn = add_node(root, {prod_zh, prod_en, "", "", {}});
                        Rtree_item_set_expanded(pn, R_TRUE);
                        it = product_nodes.emplace(prod_en, pn).first;
                    }
                    parent = it->second;
                    product_indices[prod_en].push_back(i);
                }
                const std::string body_name = (app && !app->name.empty())
                                                  ? app->name
                                                  : ("Body #" + std::to_string(i + 1));
                char label[256];
                std::snprintf(label, sizeof(label), "%s  (%zu△)", body_name.c_str(), brep_tris[i]);
                std::snprintf(detail_zh, sizeof(detail_zh),
                              "节点: %s\n所属产品: %s\n面数: %zu  三角面: %zu",
                              body_name.c_str(), prod_zh.c_str(), brep_faces[i], brep_tris[i]);
                std::snprintf(detail_en, sizeof(detail_en),
                              "Node: %s\nProduct: %s\nFaces: %zu  Triangles: %zu",
                              body_name.c_str(), prod_en.c_str(), brep_faces[i], brep_tris[i]);
                add_node(parent, {label, label, detail_zh, detail_en, {i}});
            }
            if (group_by_product) {
                for (const auto& [prod_key, pn] : product_nodes) {
                    auto& info = a.tree_nodes[pn];
                    info.solid_indices = std::move(product_indices[prod_key]);
                    std::snprintf(detail_zh, sizeof(detail_zh),
                                  "产品: %s\n包含 BRep: %zu", info.label_zh.c_str(), info.solid_indices.size());
                    std::snprintf(detail_en, sizeof(detail_en),
                                  "Product: %s\nB-Rep Count: %zu", info.label_en.c_str(), info.solid_indices.size());
                    info.detail_zh = detail_zh;
                    info.detail_en = detail_en;
                }
            }
        }

        if (!a.free_curves.empty()) {
            char hdr_zh[128];
            char hdr_en[128];
            std::snprintf(hdr_zh, sizeof(hdr_zh), "自由曲线 (%zu)", a.free_curves.size());
            std::snprintf(hdr_en, sizeof(hdr_en), "Free Curves (%zu)", a.free_curves.size());
            const Rid croot = add_node(root,
                                       {hdr_zh, hdr_en,
                                        "自由曲线总数: " + std::to_string(a.free_curves.size()),
                                        "Total free curves: " + std::to_string(a.free_curves.size()),
                                        all_curve_solid_indices});
            constexpr size_t kMaxChildrenPerGroup = 100;
            for (const auto& key : gorder) {
                const auto& idxs = cgroups[key];
                const std::string disp_zh = key.empty() ? "未分组" : key;
                const std::string disp_en = key.empty() ? "Ungrouped" : key;
                std::vector<size_t> g_solid_indices;
                if (const auto sit = curve_group_solid_idx.find(key); sit != curve_group_solid_idx.end()) {
                    g_solid_indices.push_back(sit->second);
                }
                char glabel_zh[256];
                char glabel_en[256];
                std::snprintf(glabel_zh, sizeof(glabel_zh), "%s (%zu)", disp_zh.c_str(), idxs.size());
                std::snprintf(glabel_en, sizeof(glabel_en), "%s (%zu)", disp_en.c_str(), idxs.size());
                const Rid gn = add_node(croot,
                                        {glabel_zh, glabel_en,
                                         "曲线分组: " + disp_zh + "\n数量: " + std::to_string(idxs.size()),
                                         "Curve group: " + disp_en + "\nCount: " + std::to_string(idxs.size()),
                                         g_solid_indices});
                const size_t show = std::min(idxs.size(), kMaxChildrenPerGroup);
                for (size_t k = 0; k < show; ++k) {
                    const auto& fc = a.free_curves[idxs[k]];
                    const std::string cname = !fc.name.empty() ? fc.name : ("Curve #" + std::to_string(idxs[k] + 1));
                    add_node(gn,
                             {cname, cname,
                              "曲线: " + cname + "\n分组: " + disp_zh,
                              "Curve: " + cname + "\nGroup: " + disp_en,
                              g_solid_indices});
                }
                if (idxs.size() > show) {
                    char more_zh[128];
                    char more_en[128];
                    std::snprintf(more_zh, sizeof(more_zh), "… 其余 %zu 条曲线", idxs.size() - show);
                    std::snprintf(more_en, sizeof(more_en), "… %zu more curves", idxs.size() - show);
                    add_node(gn, {more_zh, more_en, more_zh, more_en, g_solid_indices});
                }
            }
            Rtree_item_set_expanded(croot, a.free_curves.size() <= 32 ? R_TRUE : R_FALSE);
        }

        if (!res.free_points.empty()) {
            std::vector<size_t> pts_solid_indices;
            if (free_points_solid_idx != static_cast<size_t>(-1)) {
                pts_solid_indices.push_back(free_points_solid_idx);
            }
            char hdr_zh[128];
            char hdr_en[128];
            std::snprintf(hdr_zh, sizeof(hdr_zh), "自由点 (%zu)", res.free_points.size());
            std::snprintf(hdr_en, sizeof(hdr_en), "Free Points (%zu)", res.free_points.size());
            const Rid proot = add_node(root,
                                       {hdr_zh, hdr_en,
                                        "自由点总数: " + std::to_string(res.free_points.size()),
                                        "Total free points: " + std::to_string(res.free_points.size()),
                                        pts_solid_indices});
            constexpr size_t kMaxPoints = 100;
            const size_t show = std::min(res.free_points.size(), kMaxPoints);
            for (size_t i = 0; i < show; ++i) {
                const auto& fp = res.free_points[i];
                const std::string pname = !fp.name.empty() ? fp.name : ("Point #" + std::to_string(i + 1));
                std::snprintf(detail_zh, sizeof(detail_zh),
                              "自由点: %s\n坐标: (%.2f, %.2f, %.2f)",
                              pname.c_str(), fp.position[0], fp.position[1], fp.position[2]);
                std::snprintf(detail_en, sizeof(detail_en),
                              "Free Point: %s\nPosition: (%.2f, %.2f, %.2f)",
                              pname.c_str(), fp.position[0], fp.position[1], fp.position[2]);
                add_node(proot, {pname, pname, detail_zh, detail_en, pts_solid_indices});
            }
            if (res.free_points.size() > show) {
                char more_zh[128];
                char more_en[128];
                std::snprintf(more_zh, sizeof(more_zh), "… 其余 %zu 个点", res.free_points.size() - show);
                std::snprintf(more_en, sizeof(more_en), "… %zu more points", res.free_points.size() - show);
                add_node(proot, {more_zh, more_en, more_zh, more_en, pts_solid_indices});
            }
            Rtree_item_set_expanded(proot, res.free_points.size() <= 32 ? R_TRUE : R_FALSE);
        }
        Rtree_view_set_selected_item(a.model_tree, root);
    }

    const double import_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const double tess_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
    a.last_stats.loaded = true;
    a.last_stats.filename = fname;
    a.last_stats.import_ms = import_ms;
    a.last_stats.tess_ms = tess_ms;
    a.last_stats.warnings = res.warnings.size();
    a.last_stats.brep_count = a.breps.size();
    a.last_stats.solid_count = res.solid_count;
    a.last_stats.shell_count = res.shell_count;
    a.last_stats.faces = total_faces;
    a.last_stats.tris = total_tris;
    a.last_stats.free_curves = a.free_curves.size();
    a.last_stats.free_points = res.free_points.size();
    a.last_stats.entity_count = res.entity_count;

    const std::string status_str = FormatStatusText(a.last_stats);
    const std::string stats_str = FormatStatsText(a.last_stats);
    SetStatus(status_str);
    SetStats(stats_str);

    if (std::getenv("SMLIB_VIEWER_SMOKE_FRAMES")) {
        std::printf("%s  |  %s\n", status_str.c_str(), stats_str.c_str());
        std::fflush(stdout);
    }
}

void OnOpenClicked(Rid, void*)
{
    auto& a = App();
    static const RFileFilter filters[] = {
        {"STEP Files", "*.step;*.stp;*.STEP;*.STP"},
        {"All Files", "*"}};
    RFileDialogDesc desc{};
    desc.parent = a.window;
    desc.title = Tr("打开 STEP 文件", "Open STEP File");
    desc.filters = filters;
    desc.filter_count = 2;

    const char* selected = Rfile_dialog_open(&desc);
    if (!selected || !selected[0]) {
        return;
    }
    LoadStepPath(std::filesystem::path(selected));
}

void OnViewportResized(Rid, int width, int height, void*)
{
    App().vsg.Resize(width, height);
}

int OnViewportEvent(Rid widget, const REvent* ev, void*)
{
    auto& a = App();
    if (!ev) {
        return R_FALSE;
    }
    switch (ev->type) {
    case R_EVENT_MOUSE_DOWN:
        a.dragging = true;
        a.drag_button = ev->button;
        a.last_x = ev->x;
        a.last_y = ev->y;
        return R_TRUE;
    case R_EVENT_MOUSE_UP:
        a.dragging = false;
        return R_TRUE;
    case R_EVENT_MOUSE_MOVE:
        if (a.dragging) {
            const float dx = ev->x - a.last_x;
            const float dy = ev->y - a.last_y;
            a.last_x = ev->x;
            a.last_y = ev->y;
            if (a.drag_button == 0) {
                a.vsg.Orbit(dx, dy);
            } else {
                a.vsg.Pan(dx, dy);
            }
            Rwidget_invalidate(widget);
            return R_TRUE;
        }
        break;
    case R_EVENT_MOUSE_WHEEL:
        a.vsg.Zoom(ev->wheel_y);
        Rwidget_invalidate(widget);
        return R_TRUE;
    case R_EVENT_KEY_DOWN:
        if (ev->key == R_KEY_F) {
            a.vsg.FitAll();
            Rwidget_invalidate(widget);
            return R_TRUE;
        }
        if (ev->key == R_KEY_1) {
            a.vsg.SetViewPreset(ViewPreset::Isometric);
            Rwidget_invalidate(widget);
            return R_TRUE;
        }
        if (ev->key == R_KEY_2) {
            a.vsg.SetViewPreset(ViewPreset::Front);
            Rwidget_invalidate(widget);
            return R_TRUE;
        }
        if (ev->key == R_KEY_3) {
            a.vsg.SetViewPreset(ViewPreset::Top);
            Rwidget_invalidate(widget);
            return R_TRUE;
        }
        if (ev->key == R_KEY_4) {
            a.vsg.SetViewPreset(ViewPreset::Right);
            Rwidget_invalidate(widget);
            return R_TRUE;
        }
        break;
    default:
        break;
    }
    return R_FALSE;
}

void OnFrame(double, void*)
{
    auto& a = App();
    if (!Rwindow_is_valid(a.window)) {
        return;
    }
    bool image_view_changed = false;
    if (a.vsg.RenderIfNeeded(image_view_changed)) {
        const uint64_t view_handle = a.vsg.ColorImageViewHandle();
        if (view_handle != 0) {
            if (a.viewport_texture == R_INVALID_ID) {
                a.viewport_texture = Rvulkan_texture_create_from_image_view(
                    view_handle, 0, a.vsg.Width(), a.vsg.Height());
                Rviewport_set_texture(a.viewport_widget, a.viewport_texture);
            } else if (image_view_changed) {
                Rvulkan_texture_set_image_view(
                    a.viewport_texture, view_handle, 0, a.vsg.Width(), a.vsg.Height());
                a.vsg.ReleaseRetiredTargets();
            }
            Rwidget_invalidate(a.viewport_widget);
        }
    }
}

void WireButton(Rid win, const char* name, void (*cb)(Rid, void*))
{
    const Rid id = Rwidget_find(win, name);
    if (id != R_INVALID_ID) {
        Rbutton_set_clicked_callback(id, cb, nullptr);
    }
}

} // namespace

int main(int argc, char** argv)
{
    auto& a = App();

    // 1. Query required Vulkan extensions from Raven BEFORE Rinit_ex
    Ruint inst_count = 0;
    Ruint dev_count = 0;
    const char* const* r_inst_exts = Rvulkan_get_required_instance_extensions(&inst_count);
    const char* const* r_dev_exts = Rvulkan_get_required_device_extensions(&dev_count);
    std::vector<const char*> inst_exts(r_inst_exts, r_inst_exts + inst_count);
    std::vector<const char*> dev_exts(r_dev_exts, r_dev_exts + dev_count);

    // 2. Create shared Vulkan device owned by VSG
    std::string vk_err;
    if (!a.vsg.InitDevice(inst_exts, dev_exts, vk_err)) {
        std::fprintf(stderr, "Failed to initialize VSG Vulkan device: %s\n", vk_err.c_str());
        return 1;
    }

    // 3. Hand shared Vulkan device & queue lock to Raven
    const auto h = a.vsg.DeviceHandles();
    Rvulkan_set_external_device(h.instance, h.physical_device, h.device,
                                h.graphics_queue, h.graphics_queue_family);
    Rvulkan_set_queue_lock_callbacks(QueueLockCb, QueueUnlockCb, &a.vsg.QueueMutex());

    // 4. Initialize Raven with Vulkan backend
    RInitDesc init_desc{};
    init_desc.backend = R_BACKEND_VULKAN;
    init_desc.app_name = "SMLibStep Viewer";
    Rerror_set_callback(RavenErrorCb);
    if (!Rinit_ex(&init_desc)) {
        std::fprintf(stderr, "Failed to initialize Raven GUI.\n");
        a.vsg.Shutdown();
        return 1;
    }

    const bool initial_dark = (Rtheme_get_system_dark() != 0);
    Rlook_set(initial_dark ? R_LOOK_RAVEN_DARK : R_LOOK_RAVEN_LIGHT);
    Rtheme_set_dark(initial_dark ? R_TRUE : R_FALSE);
    a.vsg.SetDarkTheme(initial_dark);

    // 5. Create window from inline XML layout
    a.window = Rwindow_create_from_xml(kMainWindowXml, sizeof(kMainWindowXml) - 1);
    if (!Rwindow_is_valid(a.window)) {
        std::fprintf(stderr, "Failed to create Raven window from XML.\n");
        Rshutdown();
        a.vsg.Shutdown();
        return 1;
    }
    Rwindow_set_close_callback(
        a.window,
        [](Rid, void*) -> int {
            Rquit(0);
            return R_FALSE;
        },
        nullptr);

    a.viewport_widget = Rwidget_find(a.window, "viewport3d");
    a.model_tree = Rwidget_find(a.window, "model_tree");
    a.tree_title_label = Rwidget_find(a.window, "tree_title_label");
    a.node_info_label = Rwidget_find(a.window, "node_info_label");
    a.status_label = Rwidget_find(a.window, "status_label");
    a.stats_label = Rwidget_find(a.window, "stats_label");

    a.btn_open = Rwidget_find(a.window, "btn_open");
    a.btn_clear = Rwidget_find(a.window, "btn_clear");
    a.btn_iso = Rwidget_find(a.window, "btn_iso");
    a.btn_front = Rwidget_find(a.window, "btn_front");
    a.btn_top = Rwidget_find(a.window, "btn_top");
    a.btn_right = Rwidget_find(a.window, "btn_right");
    a.btn_fit = Rwidget_find(a.window, "btn_fit");
    a.btn_wire = Rwidget_find(a.window, "btn_wire");
    a.btn_grid = Rwidget_find(a.window, "btn_grid");
    a.btn_theme = Rwidget_find(a.window, "btn_theme");
    a.btn_lang = Rwidget_find(a.window, "btn_lang");

    if (a.model_tree != R_INVALID_ID) {
        Rtree_view_set_selection_changed_callback(a.model_tree, OnTreeSelectionChanged, nullptr);
    }
    if (a.viewport_widget != R_INVALID_ID) {
        Rviewport_set_resize_callback(a.viewport_widget, OnViewportResized, nullptr);
        Rwidget_set_event_callback(a.viewport_widget, OnViewportEvent, nullptr);
    }

    WireButton(a.window, "btn_open", OnOpenClicked);
    WireButton(a.window, "btn_clear", [](Rid, void*) {
        auto& st = App();
        st.last_stats = LastLoadStats{};
        st.scene_cleared = true;
        ClearBreps();
        st.vsg.ClearScene();
        if (st.viewport_widget != R_INVALID_ID) {
            Rwidget_invalidate(st.viewport_widget);
        }
        SetStatus(Tr("已清空场景", "Scene cleared"));
        SetStats(FormatStatsText(st.last_stats));
    });
    WireButton(a.window, "btn_iso", [](Rid, void*) {
        App().vsg.SetViewPreset(ViewPreset::Isometric);
    });
    WireButton(a.window, "btn_front", [](Rid, void*) {
        App().vsg.SetViewPreset(ViewPreset::Front);
    });
    WireButton(a.window, "btn_top", [](Rid, void*) {
        App().vsg.SetViewPreset(ViewPreset::Top);
    });
    WireButton(a.window, "btn_right", [](Rid, void*) {
        App().vsg.SetViewPreset(ViewPreset::Right);
    });
    WireButton(a.window, "btn_fit", [](Rid, void*) {
        App().vsg.FitAll();
    });
    WireButton(a.window, "btn_wire", [](Rid, void*) {
        auto& v = App().vsg;
        v.SetWireframe(!v.Wireframe());
    });
    WireButton(a.window, "btn_grid", [](Rid, void*) {
        auto& v = App().vsg;
        v.SetShowGrid(!v.ShowGrid());
    });
    WireButton(a.window, "btn_theme", [](Rid, void*) {
        auto& v = App().vsg;
        const bool next_dark = !v.DarkTheme();
        v.SetDarkTheme(next_dark);
        Rlook_set(next_dark ? R_LOOK_RAVEN_DARK : R_LOOK_RAVEN_LIGHT);
        Rtheme_set_dark(next_dark ? R_TRUE : R_FALSE);
    });
    WireButton(a.window, "btn_lang", [](Rid, void*) {
        auto& st = App();
        st.lang = (st.lang == Language::ZhCN) ? Language::EnUS : Language::ZhCN;
        ApplyLanguage();
    });

    ApplyLanguage();

    // 6. Optional initial STEP file passed on CLI
    if (argc > 1 && argv[1] && argv[1][0]) {
        LoadStepPath(std::filesystem::path(argv[1]));
    }

    Rset_frame_callback(OnFrame, nullptr);

    // Optional smoke-test frame limit via SMLIB_VIEWER_SMOKE_FRAMES=N
    int smoke_frames = 0;
#ifdef _MSC_VER
    {
        char* env_buf = nullptr;
        size_t env_len = 0;
        if (_dupenv_s(&env_buf, &env_len, "SMLIB_VIEWER_SMOKE_FRAMES") == 0 && env_buf) {
            smoke_frames = std::max(1, std::atoi(env_buf));
            std::free(env_buf);
        }
    }
#else
    if (const char* env_buf = std::getenv("SMLIB_VIEWER_SMOKE_FRAMES")) {
        smoke_frames = std::max(1, std::atoi(env_buf));
    }
#endif
    if (smoke_frames > 0) {
        for (int i = 0; i < smoke_frames && Rwindow_is_valid(a.window); ++i) {
            Rwait_frame(0.016);
        }
    } else {
        while (Rwait_frame(-1.0)) {
        }
    }

    // 7. Clean shutdown: destroy Raven objects before shared VSG device
    Rset_frame_callback(nullptr, nullptr);
    if (Rwindow_is_valid(a.window)) {
        Rwindow_destroy(a.window);
    }
    a.window = R_INVALID_ID;
    a.viewport_widget = R_INVALID_ID;
    a.model_tree = R_INVALID_ID;
    a.tree_title_label = R_INVALID_ID;
    a.node_info_label = R_INVALID_ID;
    a.status_label = R_INVALID_ID;
    a.stats_label = R_INVALID_ID;
    a.btn_open = R_INVALID_ID;
    a.btn_clear = R_INVALID_ID;
    a.btn_iso = R_INVALID_ID;
    a.btn_front = R_INVALID_ID;
    a.btn_top = R_INVALID_ID;
    a.btn_right = R_INVALID_ID;
    a.btn_fit = R_INVALID_ID;
    a.btn_wire = R_INVALID_ID;
    a.btn_grid = R_INVALID_ID;
    a.btn_theme = R_INVALID_ID;
    a.btn_lang = R_INVALID_ID;
    if (a.viewport_texture != R_INVALID_ID) {
        Rtexture_destroy(a.viewport_texture);
        a.viewport_texture = R_INVALID_ID;
    }
    Rshutdown();
    ClearBreps();
    a.vsg.Shutdown();
    return 0;
}
