#include <assimp/config.h>
#include <assimp/material.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <array>
#include <assimp/Importer.hpp>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <vector>
struct Part {
    std::map<std::array<float, 3>, size_t> index;
    std::vector<std::array<float, 3>> v;
    std::vector<std::array<size_t, 3>> f;
    size_t add(aiVector3D p) {
        std::array<float, 3> x{p.x, p.y, p.z};
        auto [it, inserted] = index.emplace(x, v.size() + 1);
        if (inserted) v.push_back(x);
        return it->second;
    }
};
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    Assimp::Importer im;
    im.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION, true);
    auto s = im.ReadFile(argv[1], aiProcess_Triangulate | aiProcess_ValidateDataStructure);
    if (!s || !s->mRootNode) {
        std::cerr << im.GetErrorString();
        return 2;
    }
    std::map<unsigned, Part> parts;
    size_t deg = 0;
    std::function<void(aiNode*, aiMatrix4x4)> walk = [&](aiNode* n, aiMatrix4x4 t) {
        t = t * n->mTransformation;
        for (unsigned k = 0; k < n->mNumMeshes; k++) {
            auto m = s->mMeshes[n->mMeshes[k]];
            auto& p = parts[m->mMaterialIndex];
            for (unsigned i = 0; i < m->mNumFaces; i++) {
                auto f = m->mFaces[i];
                if (f.mNumIndices != 3) continue;
                auto a = t * m->mVertices[f.mIndices[0]], b = t * m->mVertices[f.mIndices[1]],
                     c = t * m->mVertices[f.mIndices[2]];
                if (((b - a) ^ (c - a)).SquareLength() < 1e-24) {
                    deg++;
                    continue;
                }
                p.f.push_back({p.add(a), p.add(b), p.add(c)});
            }
        }
        for (unsigned i = 0; i < n->mNumChildren; i++) walk(n->mChildren[i], t);
    };
    walk(s->mRootNode, aiMatrix4x4());
    for (auto& [id, p] : parts) {
        if (p.f.empty()) continue;
        // Indexed binary STL is not compact; write deduplicated OBJ with source float precision.
        std::string path = std::string(argv[2]) + "_" + std::to_string(id) + ".obj";
        std::ofstream o(path);
        o << std::setprecision(9);
        for (auto v : p.v) o << "v " << v[0] << " " << v[1] << " " << v[2] << "\n";
        for (auto f : p.f) o << "f " << f[0] << " " << f[1] << " " << f[2] << "\n";
        aiColor4D c(.8, .8, .8, 1);
        aiGetMaterialColor(s->mMaterials[id], AI_MATKEY_COLOR_DIFFUSE, &c);
        float opacity = 1;
        aiGetMaterialFloat(s->mMaterials[id], AI_MATKEY_OPACITY, &opacity);
        std::cout << id << "," << path << "," << c.r << "," << c.g << "," << c.b << "," << opacity
                  << "," << p.v.size() << "," << p.f.size() << "," << deg << "\n";
    }
    return 0;
}
