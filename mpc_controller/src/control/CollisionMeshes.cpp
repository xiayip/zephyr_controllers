// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/CollisionMeshes.h>
#include <coal/BVH/BVH_model.h>
#include <coal/shape/convex.h>
#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <vector>

namespace zephyr::mpc {
size_t accelerateConvexCollisionMeshes(pinocchio::GeometryModel& geometry) {
    size_t converted = 0;
    for (auto& object : geometry.geometryObjects) {
        const auto* mesh = dynamic_cast<const coal::BVHModelBase*>(object.geometry.get());
        // Bounded configuration work; large or non-triangle meshes keep their BVH.
        if (!mesh || !mesh->vertices || !mesh->tri_indices || mesh->num_tris < 4 ||
            mesh->num_tris > 4096 || mesh->num_vertices > 12288) continue;
        auto points = std::make_shared<std::vector<coal::Vec3s>>();
        auto faces = std::make_shared<std::vector<coal::Triangle>>();
        std::map<std::array<double, 3>, unsigned> ids;
        std::map<std::pair<unsigned, unsigned>, std::pair<int, int>> edges;
        bool valid = true;
        for (const auto& face : *mesh->tri_indices) {
            unsigned index[3];
            for (int j = 0; j < 3; ++j) {
                const auto& p = (*mesh->vertices)[face[j]];
                if (!p.allFinite()) { valid = false; break; }
                const auto [it, inserted] = ids.emplace(std::array<double, 3>{p.x(), p.y(), p.z()}, points->size());
                if (inserted) points->push_back(p);
                index[j] = it->second;
            }
            if (!valid) break;
            faces->emplace_back(index[0], index[1], index[2]);
            for (int j = 0; j < 3; ++j) {
                const auto a = index[j], b = index[(j + 1) % 3];
                if (a == b) valid = false;
                auto& edge = edges[{std::min(a, b), std::max(a, b)}];
                ++edge.first; edge.second += a < b ? 1 : -1;
            }
        }
        if (!valid || points->size() < 4) continue;
        std::vector<std::vector<unsigned>> neighbors(points->size());
        for (const auto& [edge, count] : edges) {
            if (count.first != 2 || count.second != 0) valid = false;
            neighbors[edge.first].push_back(edge.second);
            neighbors[edge.second].push_back(edge.first);
        }
        if (!valid) continue;
        std::vector<bool> visited(points->size());
        std::vector<unsigned> pending{0}; visited[0] = true;
        for (size_t i = 0; i < pending.size(); ++i)
            for (const auto j : neighbors[pending[i]]) if (!visited[j]) {
                visited[j] = true; pending.push_back(j);
            }
        if (pending.size() != points->size()) continue;
        for (const auto& face : *faces) {
            const auto& a = (*points)[face[0]];
            Eigen::Vector3d normal = ((*points)[face[1]] - a).cross((*points)[face[2]] - a);
            if (normal.norm() < 1e-14) { valid = false; break; }
            normal.normalize();
            for (const auto& p : *points) if (normal.dot(p - a) > 1e-7) { valid = false; break; }
            if (!valid) break;
        }
        if (!valid) continue;
        auto convex = std::make_shared<coal::Convex<coal::Triangle>>(
            points, points->size(), faces, faces->size());
        if (!(convex->computeVolume() > 1e-18)) continue;
        convex->computeLocalAABB();
        object.geometry = std::move(convex);
        ++converted;
    }
    return converted;
}
}  // namespace zephyr::mpc
