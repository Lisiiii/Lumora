#pragma once

#include <array>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "datadefine.hpp"

class OBJLoader {
public:
    struct Meshes {
        std::vector<data::Vertex> vertices;
        std::vector<std::array<int, 3>> indices;
    };

    OBJLoader() = delete;

    static Meshes load(const std::string& path) {
        std::vector<Eigen::Vector3f> positions;
        std::vector<Eigen::Vector2f> uvs;
        std::vector<Eigen::Vector3f> normals;

        struct RawCorner {
            int v, vt, vn;
        };
        std::vector<std::vector<RawCorner>> raw_faces;

        std::ifstream file(path);
        if (!file)
            return {};

        std::string line;
        while (std::getline(file, line)) {
            std::istringstream iss(line);
            std::string tag;
            iss >> tag;
            if (tag.empty() || tag[0] == '#')
                continue;

            if (tag == "v") {
                float x, y, z;
                iss >> x >> y >> z;
                positions.emplace_back(x, y, z);
            } else if (tag == "vt") {
                float u, v;
                iss >> u >> v;
                uvs.emplace_back(u, v);
            } else if (tag == "vn") {
                float x, y, z;
                iss >> x >> y >> z;
                normals.emplace_back(x, y, z);
            } else if (tag == "f") {
                std::vector<RawCorner> corners;
                std::string token;
                while (iss >> token) {
                    std::istringstream ts(token);
                    std::string vs, vts, vns;
                    std::getline(ts, vs, '/');
                    std::getline(ts, vts, '/');
                    std::getline(ts, vns, '/');
                    RawCorner c;
                    c.v = parse_index(vs, static_cast<int>(positions.size()));
                    c.vt = parse_index(vts, static_cast<int>(uvs.size()));
                    c.vn = parse_index(vns, static_cast<int>(normals.size()));
                    corners.push_back(c);
                }
                if (corners.size() >= 3)
                    raw_faces.push_back(std::move(corners));
            }
        }

        Meshes original_meshes;
        std::unordered_map<CornerKey, int, CornerKeyHash> vertex_map;
        vertex_map.reserve(positions.size());

        for (const auto& face : raw_faces) {
            // 扇形三角化: (0, 1, 2), (0, 2, 3), ...
            for (size_t i = 1; i + 1 < face.size(); ++i) {
                const RawCorner* tri_corners[3] = { &face[0], &face[i], &face[i + 1] };
                std::array<int, 3> tri_idx;
                for (int k = 0; k < 3; ++k) {
                    const RawCorner& c = *tri_corners[k];
                    CornerKey key { c.v, c.vt, c.vn };
                    auto it = vertex_map.find(key);
                    if (it != vertex_map.end()) {
                        tri_idx[k] = it->second;
                        continue;
                    }
                    data::Vertex vert;
                    if (c.v >= 0 && c.v < static_cast<int>(positions.size())) {
                        const auto& p = positions[c.v];
                        vert.position = data::Vec4 { p.x(), p.y(), p.z(), 1.0f };
                    } else {
                        vert.position = data::Vec4 { 0, 0, 0, 1 };
                    }
                    vert.uv = (c.vt >= 0 && c.vt < static_cast<int>(uvs.size()))
                        ? data::Vec2 { uvs[c.vt].x(), uvs[c.vt].y() }
                        : data::Vec2 { 0, 0 };
                    vert.normal = (c.vn >= 0 && c.vn < static_cast<int>(normals.size()))
                        ? data::Vec3 { normals[c.vn].x(), normals[c.vn].y(), normals[c.vn].z() }
                        : data::Vec3 { 0, 0, 0 };
                    vert.color = data::Vec4 { 0.5, 0.5, 0.5, 1 };
                    int new_idx = static_cast<int>(original_meshes.vertices.size());
                    original_meshes.vertices.push_back(vert);
                    vertex_map.emplace(key, new_idx);
                    tri_idx[k] = new_idx;
                }
                original_meshes.indices.push_back(tri_idx);
            }
        }

        fill_missing_normals(original_meshes);
        return original_meshes;
    }

private:
    struct CornerKey {
        int v, vt, vn;
        bool operator==(const CornerKey& o) const {
            return v == o.v && vt == o.vt && vn == o.vn;
        }
    };

    struct CornerKeyHash {
        std::size_t operator()(const CornerKey& k) const noexcept {
            std::size_t h = 0;
            auto mix = [&h](std::size_t x) {
                h ^= x + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            };
            mix(std::hash<int> {}(k.v));
            mix(std::hash<int> {}(k.vt));
            mix(std::hash<int> {}(k.vn));
            return h;
        }
    };

    static int parse_index(const std::string& str, int size) {
        if (str.empty())
            return -1;
        int idx = std::stoi(str);
        if (idx > 0)
            return idx - 1;
        if (idx < 0)
            return size + idx;
        return -1;
    }

    static void fill_missing_normals(Meshes& mesh) {
        for (const auto& tri : mesh.indices) {
            data::Vertex& v0 = mesh.vertices[tri[0]];
            data::Vertex& v1 = mesh.vertices[tri[1]];
            data::Vertex& v2 = mesh.vertices[tri[2]];

            bool need_n0 = v0.normal.squaredNorm() < 1e-12f;
            bool need_n1 = v1.normal.squaredNorm() < 1e-12f;
            bool need_n2 = v2.normal.squaredNorm() < 1e-12f;
            if (!need_n0 && !need_n1 && !need_n2)
                continue;

            Eigen::Vector3f p0(v0.position.x(), v0.position.y(), v0.position.z());
            Eigen::Vector3f p1(v1.position.x(), v1.position.y(), v1.position.z());
            Eigen::Vector3f p2(v2.position.x(), v2.position.y(), v2.position.z());
            Eigen::Vector3f fn = (p1 - p0).cross(p2 - p0);
            if (fn.squaredNorm() < 1e-12f)
                continue;
            fn.normalize();

            if (need_n0)
                v0.normal = fn;
            if (need_n1)
                v1.normal = fn;
            if (need_n2)
                v2.normal = fn;
        }
    }
};