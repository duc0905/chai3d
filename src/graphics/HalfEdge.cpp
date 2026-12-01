#include "HalfEdge.h"
#include "math/CVector3d.h"
#include <unordered_map>
#include <utility>

struct PairHash {
  std::size_t
  operator()(const std::pair<unsigned int, unsigned int> &p) const noexcept {
    return (std::size_t(p.first) << 32) |
           p.second; // simple mix if 32-bit into 64-bit
  }
};

namespace MyStuff {

// NOTE: AI code for de-duplicating the vertices
struct QuantizedPos {
  long long x, y, z;
  bool operator==(const QuantizedPos &other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct QuantizedPosHash {
  std::size_t operator()(const QuantizedPos &p) const {
    std::size_t h1 = std::hash<long long>{}(p.x);
    std::size_t h2 = std::hash<long long>{}(p.y);
    std::size_t h3 = std::hash<long long>{}(p.z);
    return h1 ^ (h2 << 1) ^ (h3 << 2);
  }
};

void weldDuplicateVertices(chai3d::cMesh &mesh, double tolerance = 1e-6) {
  unsigned int oldNumVerts = mesh.m_vertices->getNumElements();
  unsigned int numTris = mesh.m_triangles->getNumElements();
  if (oldNumVerts == 0 || numTris == 0)
    return;

  double invTol = 1.0 / tolerance;
  std::unordered_map<QuantizedPos, unsigned int, QuantizedPosHash> lookup;
  std::vector<unsigned int> remap(oldNumVerts);

  chai3d::cVertexArrayPtr newVertices = chai3d::cVertexArray::create(
      mesh.m_vertices->getUseNormalData(),
      mesh.m_vertices->getUseTexCoordData(), mesh.m_vertices->getUseColorData(),
      mesh.m_vertices->getUseTangentData(),
      mesh.m_vertices->getUseBitangentData(),
      mesh.m_vertices->getUseUserData());

  // 1. Deduplicate vertices by quantized position
  for (unsigned int i = 0; i < oldNumVerts; ++i) {
    chai3d::cVector3d pos = mesh.m_vertices->getLocalPos(i);
    QuantizedPos key{static_cast<long long>(std::llround(pos.x() * invTol)),
                     static_cast<long long>(std::llround(pos.y() * invTol)),
                     static_cast<long long>(std::llround(pos.z() * invTol))};

    auto it = lookup.find(key);
    if (it != lookup.end()) {
      remap[i] = it->second;
    } else {
      unsigned int newIdx = newVertices->newVertex();
      newVertices->setLocalPos(newIdx, pos);
      if (mesh.m_vertices->getUseNormalData())
        newVertices->setNormal(newIdx, mesh.m_vertices->getNormal(i));
      if (mesh.m_vertices->getUseTexCoordData())
        newVertices->setTexCoord(newIdx, mesh.m_vertices->getTexCoord(i));
      if (mesh.m_vertices->getUseColorData())
        newVertices->setColor(newIdx, mesh.m_vertices->getColor(i));

      lookup[key] = newIdx;
      remap[i] = newIdx;
    }
  }

  // 2. Remap triangle vertex indices
  for (unsigned int t = 0; t < numTris; ++t) {
    unsigned int v0 = remap[mesh.m_triangles->getVertexIndex0(t)];
    unsigned int v1 = remap[mesh.m_triangles->getVertexIndex1(t)];
    unsigned int v2 = remap[mesh.m_triangles->getVertexIndex2(t)];
    mesh.m_triangles->setVertices(t, v0, v1, v2);
  }

  // 3. Swap in the welded vertex array and refresh normals/buffers
  mesh.m_vertices = newVertices;
  mesh.computeAllNormals();
  mesh.markForUpdate(false);
}
// End AI code

BasicHEMesh fromChai3DMesh(chai3d::cMesh &cmesh) {
  weldDuplicateVertices(cmesh);

  BasicHEMesh heMesh;
  std::unordered_map<std::pair<unsigned int, unsigned int>, unsigned int,
                     PairHash>
      edges_map;

  unsigned int nTriangles = cmesh.m_triangles->getNumElements();
  unsigned int nVertices = cmesh.m_vertices->getNumElements();

  heMesh.verts.assign(nVertices, {});
  heMesh.faces.assign(nTriangles, {});
  heMesh.edges.reserve(nTriangles * 3);

  // Initalize the vertices
  for (unsigned int i = 0; i < nVertices; ++i) {
    cVector3d pos = cmesh.m_vertices->getLocalPos(i);
    heMesh.verts[i].pos = pos;
  }

  // Build faces and half edges
  for (unsigned int i = 0; i < nTriangles; i++) {
    unsigned int currNEdges = heMesh.edges.size();

    unsigned int v0 = cmesh.m_triangles->getVertexIndex0(i);
    unsigned int v1 = cmesh.m_triangles->getVertexIndex1(i);
    unsigned int v2 = cmesh.m_triangles->getVertexIndex2(i);

    // e0 = (v0, v1), e1 = (v1, v2), e2 = (v2, v0)
    HE_Edge e0, e1, e2;

    e0.source = v0;
    e1.source = v1;
    e2.source = v2;

    e0.next = currNEdges + 1; // points to e1
    e1.next = currNEdges + 2; // points to e2
    e2.next = currNEdges;     // points to e0

    e0.face = e1.face = e2.face = i;

    heMesh.faces[i].edge = heMesh.edges.size();

    heMesh.edges.push_back(e0);
    heMesh.edges.push_back(e1);
    heMesh.edges.push_back(e2);

    edges_map.insert({{v0, v1}, currNEdges});
    edges_map.insert({{v1, v2}, currNEdges + 1});
    edges_map.insert({{v2, v0}, currNEdges + 2});
  }

  // Link the pairs
  for (auto &he : heMesh.edges) {
    unsigned int currVert = he.source;
    unsigned int theOtherVert = heMesh.edges[he.next].source;

    auto it = edges_map.find({theOtherVert, currVert});

    if (it == edges_map.end()) {
      // This is the mesh border
      // TODO: Handle "edge" case if needed
    } else {
      // Found the pair
      he.pair = it->second;
    }
  }

  return heMesh;
}

} // namespace MyStuff
