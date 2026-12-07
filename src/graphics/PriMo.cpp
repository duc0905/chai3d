#include "PriMo.h"
#include "Eigen/src/Core/Matrix.h"
#include "collisions/CGenericCollision.h"
#include "graphics/HalfEdge.h"
#include "math/CMaths.h"
#include "math/CMatrix3d.h"
#include "math/CVector3d.h"
#include <array>
#include <cmath>
#include <iostream>
#include <map>
#include <numbers>
#include <queue>
#include <set>
#include <vector>

namespace MyStuff {
double L2InnerProduct(std::array<cVector3d, 4> a, std::array<cVector3d, 4> b) {
  Eigen::Matrix4d mat{{4.0f, 2.0f, 2.0f, 1.0f},
                      {2.0f, 4.0f, 1.0f, 2.0f},
                      {2.0f, 1.0f, 4.0f, 2.0f},
                      {1.0f, 2.0f, 2.0f, 4.0f}};
  Eigen::Matrix<double, 3, 4> am, bm;

  for (unsigned int i = 0; i < 4; i++) {
    am(0, i) = a[i].x();
    am(1, i) = a[i].y();
    am(2, i) = a[i].z();

    bm(0, i) = b[i].x();
    bm(1, i) = b[i].y();
    bm(2, i) = b[i].z();
  }

  auto x = am * mat * bm.transpose();

  return x.sum() / 36.0f;
}

double L2InnerProduct(const std::array<double, 4> &a,
                      const std::array<double, 4> &b) {
  static const Eigen::Matrix4d mat =
      (Eigen::Matrix4d() << 4.0, 2.0, 2.0, 1.0, 2.0, 4.0, 1.0, 2.0, 2.0, 1.0,
       4.0, 2.0, 1.0, 2.0, 2.0, 4.0)
          .finished() /
      36.0f;

  Eigen::Vector4d av, bv;

  for (int i = 0; i < 4; ++i) {
    av(i) = a[i];
    bv(i) = b[i];
  }

  return (av.transpose() * mat * bv);
}

void PriMoMesh::CalculateVertexNormals() {
  for (auto &v : verts) {
    v.normal = {0.0f, 0.0f, 0.0f};
  }

  for (unsigned int fid = 0; fid < faces.size(); fid++) {
    auto es = GetEdges(*this, fid);

    auto &v0 = verts[edges[es[0]].source];
    auto &v1 = verts[edges[es[1]].source];
    auto &v2 = verts[edges[es[2]].source];

    chai3d::cVector3d v01 = v1.pos - v0.pos;
    v01.normalize();
    chai3d::cVector3d v02 = v2.pos - v0.pos;
    v02.normalize();
    chai3d::cVector3d v12 = v2.pos - v1.pos;
    v12.normalize();

    chai3d::cVector3d n = v01;
    n.cross(v02);
    n.normalize();

    // Angle weighted
    float w0 = std::acos(v01.dot(v02));
    float w1 = std::acos(-v01.dot(v12));
    float w2 = std::acos(-v02.dot(-v12));

    v0.normal += w0 * n;
    v1.normal += w1 * n;
    v2.normal += w2 * n;
  }

  for (auto &v : verts) {
    v.normal.normalize();
  }
}

float PriMoMesh::GetLocalEnergy(unsigned int fid) const {
  auto &face = faces[fid];
  auto es = GetEdges(*this, fid);

  float ret = 0.0f;

  for (auto eid : es) {
    auto &edge = edges[eid];

    // Prism face on this face
    auto a = GetPrismFace(eid);
    // Prism face on neighboring face
    auto b = GetPrismFace(edge.pair);

    b = {b[1], b[0], b[3], b[2]}; // reorder so that b0 <-> a0
                                  // b1 <-> a1 and so on
    std::array<cVector3d, 4> c{a[0] - b[0], a[1] - b[1], a[2] - b[2],
                               a[3] - b[3]};

    ret += edge.weight * L2InnerProduct(c, c);
  }

  return ret;
}

PriMoMesh::PriMoMesh(BasicHEMesh &heMesh) {
  verts.assign(heMesh.verts.size(), {});
  for (unsigned int i = 0; i < heMesh.verts.size(); i++) {
    verts[i].pos = heMesh.verts[i].pos;
    verts[i].edge = heMesh.verts[i].edge;
    verts[i].normal = {0.0f, 0.0f, 0.0f};
  }

  edges.assign(heMesh.edges.size(), {});
  for (unsigned int i = 0; i < heMesh.edges.size(); i++) {
    edges[i].source = heMesh.edges[i].source;
    edges[i].pair = heMesh.edges[i].pair;
    edges[i].next = heMesh.edges[i].next;
    edges[i].face = heMesh.edges[i].face;
  }

  faces.assign(heMesh.faces.size(), {});
  for (unsigned int i = 0; i < heMesh.faces.size(); i++) {
    faces[i].edge = heMesh.faces[i].edge;
    faces[i].translate = {0.0f, 0.0f, 0.0f};
    faces[i].rotate = {0.0f, 0.0f, 0.0f};
    faces[i].normal = {0.0f, 0.0f, 0.0f};

    unsigned int v0 = edges[faces[i].edge].source;
    unsigned int v1 = edges[edges[faces[i].edge].next].source;
    unsigned int v2 = edges[edges[edges[faces[i].edge].next].next].source;

    cVector3d v01 = verts[v1].pos - verts[v0].pos;
    cVector3d v02 = verts[v2].pos - verts[v0].pos;

    faces[i].normal = v01;
    faces[i].normal.cross(v02);

    faces[i].area = faces[i].normal.length() / 2.0f;

    faces[i].normal.normalize();

    auto es = GetEdges(*this, i);
    faces[i].centroid = {0.0f, 0.0f, 0.0f};
    for (auto e : es) {
      faces[i].centroid += verts[edges[e].source].pos;
    }
    faces[i].centroid /= 3.0f;
  }

  for (unsigned int i = 0; i < heMesh.edges.size(); i++) {
    auto &e_i = edges[i];
    auto &e_j = edges[e_i.pair];
    auto &f_i = faces[e_i.face];
    auto &f_j = faces[e_j.face];
    auto &p_i = verts[e_i.source].pos;
    auto &p_j = verts[e_j.source].pos;
    auto v_ij = p_j - p_i;

    edges[i].weight = v_ij.dot(v_ij) / (f_i.area + f_j.area);
  }

  CalculateVertexNormals();
}

void PriMoMesh::ToChai3DMesh(chai3d::cMesh &c3Mesh, float toolRadius) {
  c3Mesh.clear();

  size_t nVerts = faces.size() * 3;
  size_t nTriangles = faces.size();

  unsigned int vIdx = 0;

  c3Mesh.m_vertices->newVertices(nVerts);

  for (unsigned int i = 0; i < nTriangles; i++) {
    for (auto edgeIdx : GetEdges(*this, i)) {
      auto &edge = edges[edgeIdx];
      auto &vert = verts[edge.source];

      chai3d::cVector3d p = GetDeformedLocalPos(vert.pos, i);

      c3Mesh.m_vertices->setLocalPos(vIdx, p);
      c3Mesh.m_vertices->setColor(vIdx, 0.1f, 0.7f, 0.1f);
      vIdx++;
    }

    c3Mesh.m_triangles->newTriangle(i * 3, i * 3 + 1, i * 3 + 2);
  }

  c3Mesh.computeAllNormals();
  c3Mesh.createAABBCollisionDetector(toolRadius);
}

void PriMoMesh::UpdateChai3DMesh(chai3d::cMesh &c3Mesh, float toolRadius,
                                 bool stitch) {

  size_t nVerts = faces.size() * 3;
  size_t nTriangles = faces.size();

  if (subdivided) {
    subdivided = false;
    return ToChai3DMesh(c3Mesh, toolRadius);
  }

  if (!stitch) {
    unsigned int vIdx = 0;

    for (unsigned int i = 0; i < nTriangles; i++) {
      for (auto edgeIdx : GetEdges(*this, i)) {
        auto &edge = edges[edgeIdx];
        auto &vert = verts[edge.source];

        chai3d::cVector3d p = GetDeformedLocalPos(vert.pos, i);

        c3Mesh.m_vertices->setLocalPos(vIdx, p);
        c3Mesh.m_vertices->setColor(vIdx, 0.1f, 0.7f, 0.1f);
        vIdx++;
      }
    }
  } else {
    std::vector<bool> stitched(nVerts, false);

    for (unsigned int fid = 0; fid < faces.size(); fid++) {
      auto es = GetEdges(*this, fid);
      cVector3d p = {0.0f, 0.0f, 0.0f};

      for (unsigned int eeeeee = 0; eeeeee < 3; eeeeee++) {
        auto c3_vid = 3 * fid + eeeeee;
        auto eid = es[eeeeee];
        auto vid = edges[eid].source;
        auto e_0 = eid;
        auto e_curr = e_0;

        if (stitched[c3_vid])
          continue;

        cVector3d avg = {0.0f, 0.0f, 0.0f};
        unsigned int count = 0;

        do {
          auto &e = edges[e_curr];
          auto &v = verts[e.source];
          auto next_id = edges[e.pair].next;

          avg += GetDeformedLocalPos(v.pos, e.face);
          count++;
          stitched[c3_vid] = true;

          e_curr = next_id;
        } while (e_curr != e_0);

        avg /= count;

        do {
          auto &e = edges[e_curr];
          auto &v = verts[e.source];
          auto next_id = edges[e.pair].next;

          c3Mesh.m_vertices->setLocalPos(c3_vid, avg);
          c3Mesh.m_vertices->setColor(c3_vid, 0.1f, 0.7f, 0.1f);

          e_curr = next_id;
        } while (e_curr != e_0);
      }
    }
  }

  c3Mesh.getCollisionDetector()->update();
}

// std::vector<unsigned int>
std::vector<unsigned int>
PriMoMesh::GetFaceCount(std::set<unsigned int> &tbd) const {
  std::vector<unsigned int> count(faces.size(), 0);
  // std::map<unsigned int, int> count;
  std::queue<unsigned int> q;
  for (auto selected_face : tbd) {
    q.push(selected_face);
  }

  while (!q.empty()) {
    auto curr_face = q.front();
    q.pop();
    count[curr_face] = 2;
    // count.insert({curr_face, 2});

    for (auto e : GetEdges(*this, curr_face)) {
      auto fid = edges[edges[e].pair].face;
      if (count[fid] == 2)
        continue;

      // count[fid] += 1;
      if (++count[fid] == 2) {
        q.push(fid);
      }
    }
  }
  return count;
}

unsigned int PriMoMesh::InsertMidPoint(unsigned int eid) {
  unsigned int exid = eid;
  unsigned int eyid = edges[exid].pair;

  // new vertex, middle point
  unsigned int nvid = verts.size();
  verts.emplace_back();
  auto &nv = verts[nvid];

  nv.pos =
      (verts[edges[exid].source].pos + verts[edges[eyid].source].pos) / 2.0f;
  nv.trude =
      (verts[edges[exid].source].trude + verts[edges[eyid].source].trude) /
      2.0f;
  nv.normal =
      (verts[edges[exid].source].normal + verts[edges[eyid].source].normal) /
      2.0f;

  // new edges
  unsigned int expid = edges.size();
  unsigned int eypid = edges.size() + 1;
  edges.emplace_back();
  edges.emplace_back();
  auto &exp = edges[expid];
  auto &eyp = edges[eypid];

  exp.source = eyp.source = nvid;

  exp.next = edges[exid].next;
  eyp.next = edges[eyid].next;
  edges[exid].next = expid;
  edges[eyid].next = eypid;

  edges[exid].pair = eypid;
  exp.pair = eyid;
  edges[eyid].pair = expid;
  eyp.pair = exid;

  exp.face = edges[exid].face;
  eyp.face = edges[eyid].face;

  return nvid;
}

unsigned int PriMoMesh::HandleBorderFace(unsigned int fid, unsigned int eid) {
  auto pid = edges[edges[edges[eid].next].next].source;

  const auto fxid = fid;
  const auto fyid = faces.size();

  faces.emplace_back();

  auto &fx = faces[fxid];
  auto &fy = faces[fyid];

  auto nvid = InsertMidPoint(eid);

  const auto exid = edges.size();
  const auto eyid = edges.size() + 1;

  edges.emplace_back();
  edges.emplace_back();
  auto &ex = edges[exid];
  auto &ey = edges[eyid];

  const auto bx = eid;
  const auto by = edges[bx].next;
  const auto ty = edges[by].next;
  const auto tx = edges[ty].next;

  ex.source = nvid;
  ey.source = pid;
  ex.next = tx;
  ey.next = by;
  edges[bx].next = exid;
  edges[ty].next = eyid;
  ex.pair = eyid;
  ey.pair = exid;
  ex.face = edges[bx].face = edges[tx].face = fxid;
  ey.face = edges[by].face = edges[ty].face = fyid;

  fx.edge = exid;
  fy.edge = eyid;

  fy.normal = fx.normal;
  fy.isConstrain = fx.isConstrain;
  fy.rotate = fx.rotate;
  fy.translate = fx.translate;
  fx.area = fy.area = fx.area / 2.0f;

  fy.centroid = {0.0f, 0.0f, 0.0f};
  for (auto e : GetEdges(*this, fyid)) { // Calculate centroid
    fy.centroid += verts[edges[e].source].pos;
  }
  fy.centroid /= 3.0f;

  fx.centroid = {0.0f, 0.0f, 0.0f};
  for (auto e : GetEdges(*this, fxid)) { // Calculate centroid
    fx.centroid += verts[edges[e].source].pos;
  }
  fx.centroid /= 3.0f;

  CalculateWeight(exid);
  CalculateWeight(bx);
  edges[by].weight = edges[edges[by].pair].weight = edges[bx].weight;
  CalculateWeight(tx);
  CalculateWeight(ty);

  return nvid;
}

unsigned int PriMoMesh::HandleGrey(unsigned int eid) {
  unsigned int nvid = InsertMidPoint(eid);
  return nvid;
}

unsigned int PriMoMesh::HandleWhite(std::vector<unsigned int> &count,
                                    std::vector<unsigned int> &visited,
                                    unsigned int fid, unsigned int eid) {
  //  0 - white, 1 gray, 2 black
  visited[fid] = 1;
  std::array<unsigned int, 3> vids; // new mid-edge vertex
  auto es = GetEdges(*this, fid);
  std::array<unsigned int, 3> fids = GetIncidentFaces(*this, fid);

  for (int i = 0; i < 3; i++) {
    auto neighbour_eid = edges[es[i]].pair;

    if (count[fids[i]] == 1) {
      vids[i] = HandleBorderFace(fids[i], neighbour_eid);
    } else if (count[fids[i]] == 2) {
      if (visited[fids[i]] == 0) { // white
        vids[i] = HandleWhite(count, visited, fids[i], neighbour_eid);
      } else if (visited[fids[i]] == 1) { // grey
        vids[i] = HandleGrey(neighbour_eid);
      } else { // black
        vids[i] = edges[edges[es[i]].next].source;
      }
    }
  }

  // connect the middle
  auto &the_face = faces[fid];
  std::array<unsigned int, 3> new_faces;
  std::array<unsigned int, 3> inside_edges;
  std::array<unsigned int, 3> outside_edges;

  { // Construct new edges and faces
    for (int i = 0; i < 3; i++) {
      new_faces[i] = faces.size();
      faces.emplace_back();
    }

    for (int i = 0; i < 3; i++) {
      inside_edges[i] = edges.size();
      edges.emplace_back();
      outside_edges[i] = edges.size();
      edges.emplace_back();
    }
  }

  for (int i = 0; i < 3; i++) {
    faces[new_faces[i]].edge = es[i];
    faces[new_faces[i]].normal = faces[fid].normal;
    faces[new_faces[i]].translate = faces[fid].translate;
    faces[new_faces[i]].rotate = faces[fid].rotate;
    faces[new_faces[i]].isConstrain = faces[fid].isConstrain;
    // NOTE: Also magic
    faces[new_faces[i]].area = faces[fid].area / 4.0f;
    // NOTE: Magic
    faces[new_faces[i]].centroid =
        0.5f * (verts[edges[es[i]].source].pos + faces[fid].centroid);

    auto vvvvvvv = verts[vids[i]].pos - verts[vids[(i + 2) % 3]].pos;
    // NOTE: More magic
    auto w = 0.5f * vvvvvvv.dot(vvvvvvv) / the_face.area;

    edges[outside_edges[i]].source = vids[i];
    edges[outside_edges[i]].next = edges[es[(i + 2) % 3]].next;
    edges[outside_edges[i]].pair = inside_edges[i];
    edges[outside_edges[i]].face = new_faces[i];

    edges[inside_edges[i]].source = vids[(i + 2) % 3];
    edges[inside_edges[i]].next = inside_edges[(i + 1) % 3];
    edges[inside_edges[i]].pair = outside_edges[i];
    edges[inside_edges[i]].face = fid;

    edges[outside_edges[i]].weight = edges[inside_edges[i]].weight = w;
  }

  for (int i = 0; i < 3; i++) {
    edges[edges[es[i]].next].face = new_faces[(i + 1) % 3];
    edges[es[i]].next = outside_edges[i];
    edges[es[i]].face = new_faces[i];
  }

  faces[fid].edge = inside_edges[0];

  visited[fid] = 2;

  return edges[edges[eid].next].source;
}

void PriMoMesh::CalculateWeight(unsigned int eid) {
  auto &e_i = edges[eid];
  auto &e_j = edges[e_i.pair];
  const auto p1 = verts[e_i.source].pos;
  const auto p2 = verts[e_j.source].pos;

  const auto f_i = faces[e_i.face].area;
  const auto f_j = faces[e_j.face].area;

  const double e2 = (p1 - p2).dot(p1 - p2);
  const double denom = f_i + f_j;

  e_i.weight = e_j.weight = e2 / denom;
}

void PriMoMesh::SubdivideFaces(std::set<unsigned int> &tbd) {
  std::vector<unsigned int> visited(faces.size(), 0);
  auto count = GetFaceCount(tbd);
  int nFaces = faces.size();

  for (int i = 0; i < nFaces; i++) {
    if (count[i] == 2 && visited[i] == 0) {
      HandleWhite(count, visited, i, 0);
    }
  }

  subdivided = true;
}

void PriMoMesh::SubdivideFaceWithCentroid(unsigned int faceIdx) {

  std::array<unsigned int, 3> inward_edges;
  std::array<unsigned int, 3> outward_edges;
  std::array<unsigned int, 3> new_faces;

  unsigned int new_vIdx = verts.size();
  verts.emplace_back();
  auto &nv = verts[new_vIdx];

  subdivided = true;

  auto es = GetEdges(*this, faceIdx); // indexes

  { // Set up new vertex
    std::array<cVector3d, 3> ps;
    nv.pos = faces[faceIdx].centroid;
    for (int i = 0; i < 3; i++) {
      unsigned int eid = es[i];
      nv.trude += verts[edges[eid].source].trude;
      ps[i] = verts[edges[eid].source].pos;
    }
    nv.trude /= 3.0f;

    cVector3d v01 = ps[1] - ps[0];
    cVector3d v02 = ps[2] - ps[0];

    nv.normal = v01;
    nv.normal.cross(v02);
    nv.normal.normalize();
  }

  { // Construct new edges and faces
    new_faces[0] = faceIdx;
    new_faces[1] = faces.size();
    faces.emplace_back();
    new_faces[2] = faces.size();
    faces.emplace_back();

    for (int i = 0; i < 3; i++) {
      inward_edges[i] = edges.size();
      edges.emplace_back();
      outward_edges[i] = edges.size();
      edges.emplace_back();
    }
  }

  for (int i = 0; i < 3; i++) {
    faces[new_faces[i]].edge = es[i];
    faces[new_faces[i]].translate = faces[faceIdx].translate;
    faces[new_faces[i]].rotate = faces[faceIdx].rotate;
    faces[new_faces[i]].isConstrain = faces[faceIdx].isConstrain;
    faces[new_faces[i]].centroid = {0.0f, 0.0f, 0.0f};

    for (auto e : GetEdges(*this, new_faces[i])) { // Calculate centroid
      faces[new_faces[i]].centroid += verts[edges[e].source].pos;
    }
    faces[new_faces[i]].centroid /= 3.0f;

    edges[inward_edges[i]].source = edges[es[(i + 1) % 3]].source;
    edges[inward_edges[i]].next = outward_edges[i];
    edges[inward_edges[i]].pair = outward_edges[(i + 1) % 3];
    edges[inward_edges[i]].face = new_faces[i];

    edges[outward_edges[i]].source = new_vIdx;
    edges[outward_edges[i]].next = es[i];
    edges[outward_edges[i]].pair = inward_edges[(i + 2) % 3];
    edges[outward_edges[i]].face = new_faces[i];

    edges[es[i]].next = inward_edges[i];
    edges[es[i]].face = new_faces[i];
  }
}

void PriMoMesh::AdaptiveSubdivide() {
  auto nFaces = faces.size();
  std::set<unsigned int> tbd;

  for (unsigned int fid = 0; fid < nFaces; fid++) {
    if (faces[fid].isConstrain)
      continue;

    double face_e = GetLocalEnergy(fid);

    if (face_e > faces[fid].stiffness) {
      tbd.insert(fid);
    }
  }

  SubdivideFaces(tbd);
}

void PriMoMesh::GetPrismMesh(chai3d::cMesh &c3Mesh) const {
  unsigned int nFaces = faces.size();
  unsigned int nVerts = nFaces * 3 * 2;

  c3Mesh.m_vertices->clear();
  c3Mesh.m_triangles->clear();

  c3Mesh.m_vertices->newVertices(nVerts);

  for (unsigned int i = 0; i < faces.size(); i++) {
    auto &face = faces[i];
    auto es = GetEdges(*this, i);

    for (unsigned int j = 0; j < 3; j++) {
      auto eid = es[j];
      auto &edge = edges[eid];
      auto &vert = verts[edge.source];

      chai3d::cVector3d ePos = vert.pos + vert.trude * vert.normal;
      chai3d::cVector3d iPos = vert.pos - vert.trude * vert.normal;
      chai3d::cVector3d ep = GetDeformedLocalPos(ePos, i);
      chai3d::cVector3d ip = GetDeformedLocalPos(iPos, i);

      // Extrude
      c3Mesh.m_vertices->setLocalPos(i * 3 + j, ep);
      c3Mesh.m_vertices->setColor(i * 3 + j, 0.0f, 1.0f, 0.0f, 1.0f);

      // Intrude
      c3Mesh.m_vertices->setLocalPos(nFaces * 3 + i * 3 + j, ip);
      c3Mesh.m_vertices->setColor(nFaces * 3 + i * 3 + j, 1.0f, 0.0f, 0.0f,
                                  1.0f);
    }

    // Extrude faces
    c3Mesh.m_triangles->newTriangle(i * 3, i * 3 + 1, i * 3 + 2);
    // Intrude faces
    c3Mesh.m_triangles->newTriangle(nFaces * 3 + i * 3, nFaces * 3 + i * 3 + 1,
                                    nFaces * 3 + i * 3 + 2);
  }

  c3Mesh.setUseCulling(false);
  c3Mesh.setUseVertexColors(true);
  c3Mesh.computeAllNormals();
}

void PrimoOptimizer::HierarchicalOptimze() {
  for (auto& node : restNodes) { // This will traverse in DFS order
    auto begin = node.begin;
    auto end = node.end;

    std::set<unsigned int> tbo; // To be optimized :)
    // NOTE: TBH I should just precalculate the sets lol
    for (unsigned int i = begin; i < end; i++) tbo.insert(i);

    PatchOptimize(tbo);
  }
}

void PrimoOptimizer::PatchOptimize(std::set<unsigned int> &faceIndices) {
  // std::set<unsigned int> faceIndices;

  // for (unsigned int fid = 0; fid < mesh.faces.size(); fid++) {
  //   if (mesh.faces[fid].isConstrain)
  //     faceIndices.insert(fid);
  // }

  auto transform = FindOptimalPatchTransform(faceIndices);
  // transform.rotation.trans();

  for (const auto& fid : faceIndices) {
    auto &face = mesh.faces[fid];

    if (face.isConstrain) continue;

    chai3d::cMatrix3d r0 =
        chai3d::cRotEulerRad(face.rotate(2), face.rotate(1), face.rotate(0),
                             chai3d::cEulerOrder::C_EULER_ORDER_ZYX);

    auto r1 = transform.rotation * r0;

    double sy = std::hypot(r1(0, 0), r1(1, 0));
    double roll_x, pitch_y, yaw_z;
    constexpr double eps = 1e-9;

    if (sy > eps) {
      roll_x = std::atan2(r1(2, 1), r1(2, 2));
      pitch_y = std::atan2(-r1(2, 0), sy);
      yaw_z = std::atan2(r1(1, 0), r1(0, 0));
    } else {
      roll_x = std::atan2(-r1(1, 2), r1(1, 1));
      pitch_y = std::atan2(-r1(2, 0), sy);
      yaw_z = 0.0;
    }

    face.rotate = {roll_x, pitch_y, yaw_z};
    face.translate = transform.rotation * face.translate + transform.offset;
  }
}

PrimoOptimizer::PatchTransform PrimoOptimizer::FindOptimalPatchTranslation(
    const std::set<unsigned int> &faceIndices) const {
  return FitPatch(faceIndices, false);
}

PrimoOptimizer::PatchTransform PrimoOptimizer::FindOptimalPatchTransform(
    const std::set<unsigned int> &faceIndices) const {
  std::set<unsigned int> tbo;
  for (auto faceIdx : faceIndices) {
    if (faceIdx < mesh.faces.size() && !mesh.faces[faceIdx].isConstrain)
      tbo.insert(faceIdx);
  }
  return FitPatch(tbo, true);
}

void PrimoOptimizer::CreateTree() {
  std::vector<chai3d::cCollisionAABBBox> arr;

  for (unsigned int fid = 0; fid < mesh.faces.size(); fid++) {
    auto es = GetEdges(mesh, fid);
    chai3d::cCollisionAABBBox box;

    for (auto &eid : es) {
      box.enclose(mesh.verts[mesh.edges[eid].source].pos);
    }

    arr.push_back(box);
  }

  buildRestTree(arr, 0, mesh.faces.size(), 0);

  mesh.CalculateVertexNormals();
}

void PrimoOptimizer::swapNodes(std::vector<chai3d::cCollisionAABBBox> &arr,
                               int i, int j) {
  chai3d::cSwap(arr[i], arr[j]);

  for (auto &eid : GetEdges(mesh, i)) {
    mesh.edges[eid].face = j;
  }

  for (auto &eid : GetEdges(mesh, j)) {
    mesh.edges[eid].face = i;
  }

  chai3d::cSwap(mesh.faces[i], mesh.faces[j]);
}

int PrimoOptimizer::partition(std::vector<chai3d::cCollisionAABBBox> &arr,
                              int low, int high, int axis) {
  double pivot =
      arr[high].getCenter().get(axis); // Choose the last element as pivot
  int i = low - 1;                     // Index of smaller element

  for (int j = low; j < high; ++j) {
    if (arr[j].getCenter().get(axis) <= pivot) {
      ++i;
      swapNodes(arr, i, j);
    }
  }

  swapNodes(arr, i + 1, high);
  // std::swap(arr[i + 1], arr[high]);
  return i + 1;
}

void PrimoOptimizer::quickSort(std::vector<chai3d::cCollisionAABBBox> &arr,
                               int low, int high, int axis) {
  if (low < high) {
    int pivotIndex = partition(arr, low, high, axis);

    quickSort(arr, low, pivotIndex - 1, axis);
    quickSort(arr, pivotIndex + 1, high, axis);
  }
}

int PrimoOptimizer::buildRestTree(std::vector<chai3d::cCollisionAABBBox> &arr,
                                  unsigned int begin, unsigned int end,
                                  int depth) {
  if (begin >= end)
    return -1;
  if (depth >= MAX_DEPTH)
    return -1;

  int idx = restNodes.size();
  restNodes.emplace_back();

  // create a box to enclose all the leafs below this internal restNodes[idx]
  restNodes[idx].bounds.setEmpty();
  for (int i = begin; i < end; i++) {
    restNodes[idx].bounds.enclose(arr[i]);
  }

  int axis = restNodes[idx].bounds.getLongestAxis();
  int mid = (begin + end) / 2;

  quickSort(arr, begin, end - 1, axis);

  restNodes[idx].left = buildRestTree(arr, begin, mid, depth + 1);
  restNodes[idx].right = buildRestTree(arr, mid, end, depth + 1);
  restNodes[idx].begin = begin;
  restNodes[idx].end = end;

  return idx;
}

PrimoOptimizer::PatchTransform
PrimoOptimizer::FitPatch(const std::set<unsigned int> &faceIndices,
                         bool fitRotation) const {
  PatchTransform result;
  double totalWeight = 0.0;
  Eigen::Vector3d originA = Eigen::Vector3d::Zero();
  Eigen::Vector3d originB = Eigen::Vector3d::Zero();
  Eigen::Vector3d sumA = Eigen::Vector3d::Zero();
  Eigen::Vector3d sumB = Eigen::Vector3d::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();

  // Integrals of products of the bilinear corner basis functions.
  static const Eigen::Matrix4d gram =
      Eigen::Matrix4d{{4, 2, 2, 1}, {2, 4, 1, 2}, {2, 1, 4, 2}, {1, 2, 2, 4}} /
      36.0;
  constexpr std::array<unsigned int, 4> pairedCorner{1, 0, 3, 2};

  for (auto faceIdx : faceIndices) {
    if (faceIdx >= mesh.faces.size())
      continue;
    for (auto edgeIdx : GetEdges(mesh, faceIdx)) {
      const auto pairIdx = mesh.edges[edgeIdx].pair;
      // Unpaired mesh borders can retain the default pair index of zero.
      if (pairIdx == edgeIdx || pairIdx >= mesh.edges.size() ||
          mesh.edges[pairIdx].pair != edgeIdx)
        continue;

      const auto neighbor = mesh.edges[pairIdx].face;
      if (neighbor >= mesh.faces.size() || faceIndices.contains(neighbor))
        continue;

      const double weight = mesh.edges[edgeIdx].weight;
      if (weight <= 0.0 || !std::isfinite(weight))
        continue;

      auto a = mesh.GetPrismFace(edgeIdx);
      auto b = mesh.GetPrismFace(pairIdx);
      cVector3d centroidDelta{0.0, 0.0, 0.0};
      for (unsigned int i = 0; i < 4; ++i)
        centroidDelta += b[pairedCorner[i]] - a[i];
      result.offset += (weight / 4.0) * centroidDelta;

      if (fitRotation) {
        if (totalWeight == 0.0) {
          originA = a[0].eigen();
          originB = b[pairedCorner[0]].eigen();
        }

        Eigen::Matrix<double, 3, 4> source, target;
        for (unsigned int i = 0; i < 4; ++i) {
          source.col(i) = a[i].eigen() - originA;
          target.col(i) = b[pairedCorner[i]].eigen() - originB;
        }
        sumA += weight * source.rowwise().mean();
        sumB += weight * target.rowwise().mean();
        covariance.noalias() += weight * target * gram * source.transpose();
      }
      totalWeight += weight;
    }
  }

  if (totalWeight == 0.0)
    return result;

  result.offset /= totalWeight;
  if (fitRotation) {
    const Eigen::Vector3d meanA = sumA / totalWeight;
    const cVector3d centroidA(originA + meanA);
    covariance.noalias() -= sumB * meanA.transpose();

    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
        covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto &u = svd.matrixU();
    const auto &v = svd.matrixV();
    if (svd.rank() == 1) {
      result.rotation =
          cMatrix3d(Eigen::Quaterniond::FromTwoVectors(v.col(0), u.col(0))
                        .toRotationMatrix());
    } else if (svd.rank() >= 2) {
      Eigen::Matrix3d correction = Eigen::Matrix3d::Identity();
      if (u.determinant() * v.determinant() < 0.0)
        correction(2, 2) = -1.0;
      result.rotation = cMatrix3d(u * correction * v.transpose());
    }

    // Convert centroid displacement to translation after origin rotation.
    result.offset += centroidA - result.rotation * centroidA;
  }
  return result;
}

void PrimoOptimizer::LocalOptimize(unsigned int faceIdx) {
  auto &face = mesh.faces[faceIdx];
  auto es = GetEdges(mesh, faceIdx);

  // NOTE: Find T
  // weighted centroids of centroids of this face's prisms' faces
  cVector3d c_i = {0.0f, 0.0f, 0.0f};
  // weighted centroids of centroids of neighboring prisms' faces
  cVector3d c_s = {0.0f, 0.0f, 0.0f};

  float sum_w = 0.0f;

  for (auto eid : es) {
    auto &edge = mesh.edges[eid];
    auto &pair_edge = mesh.edges[edge.pair];
    auto &pair_face = mesh.faces[pair_edge.face];
    double w_ij = edge.weight;

    // Prism face on this face
    auto a = mesh.GetPrismFace(eid);
    // Prism face on neighboring face
    auto b = mesh.GetPrismFace(edge.pair);
    b = {b[1], b[0], b[3], b[2]}; // reorder so that b0 <-> a0
                                  // b1 <-> a1 and so on
    cVector3d centroid_a = w_ij * (a[0] + a[1] + a[2] + a[3]) / 4.0f;
    cVector3d centroid_b = w_ij * (b[0] + b[1] + b[2] + b[3]) / 4.0f;

    c_i += centroid_a;
    c_s += centroid_b;
    sum_w += w_ij;
  }

  c_i /= sum_w;
  c_s /= sum_w;

  // NOTE: Find R
  // AI code (the hard/annoying parts) because Maths is hard :)
  Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
  for (auto eid : es) {
    auto &edge = mesh.edges[eid];
    auto &pair_edge = mesh.edges[edge.pair];
    auto &pair_face = mesh.faces[pair_edge.face];
    double w_ij = edge.weight;

    // Prism face on this face
    auto a = mesh.GetPrismFace(eid);
    // Prism face on neighboring face
    auto b = mesh.GetPrismFace(edge.pair);
    b = {b[1], b[0], b[3], b[2]}; // reorder so that b0 <-> a0
                                  // b1 <-> a1 and so on

    for (int comp_a = 0; comp_a < 3; ++comp_a) {
      for (int comp_b = 0; comp_b < 3; ++comp_b) {
        std::array<cVector3d, 4> faceA(a);
        std::array<cVector3d, 4> faceB(b);

        for (int k = 0; k < 4; ++k) {
          faceA[k].set(faceA[k].x() - c_i.x(), faceA[k].y() - c_i.y(),
                       faceA[k].z() - c_i.z());

          faceB[k].set(faceB[k].x() - c_s.x(), faceB[k].y() - c_s.y(),
                       faceB[k].z() - c_s.z());
        }

        // Extract coordinate components
        std::array<cVector3d, 4> componentA;
        std::array<cVector3d, 4> componentB;

        for (int k = 0; k < 4; ++k) {
          componentA[k].set(comp_a == 0 ? faceA[k].x() : 0.0,
                            comp_a == 1 ? faceA[k].y() : 0.0,
                            comp_a == 2 ? faceA[k].z() : 0.0);

          componentB[k].set(comp_b == 0 ? faceB[k].x() : 0.0,
                            comp_b == 1 ? faceB[k].y() : 0.0,
                            comp_b == 2 ? faceB[k].z() : 0.0);
        }

        S(comp_a, comp_b) += w_ij * L2InnerProduct(componentA, componentB);
      }
    }
  }

  Eigen::Matrix4d N;

  double xx = S(0, 0);
  double xy = S(0, 1);
  double xz = S(0, 2);

  double yx = S(1, 0);
  double yy = S(1, 1);
  double yz = S(1, 2);

  double zx = S(2, 0);
  double zy = S(2, 1);
  double zz = S(2, 2);

  // clang-format off
  N <<
      xx+yy+zz, yz-zy,     zx-xz,     xy-yx,
      yz-zy,    xx-yy-zz,  xy+yx,     zx+xz,
      zx-xz,    xy+yx,    -xx+yy-zz,  yz+zy,
      xy-yx,    zx+xz,     yz+zy,    -xx-yy+zz;
  // clang-format on
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(N);

  Eigen::Vector4d q = solver.eigenvectors().col(3);

  Eigen::Quaterniond rotation(q(0), q(1), q(2), q(3));

  rotation.normalize();

  const Eigen::Matrix3d R_delta = rotation.toRotationMatrix();

  chai3d::cMatrix3d R_0_c3 =
      chai3d::cRotEulerRad(face.rotate(2), face.rotate(1), face.rotate(0),
                           chai3d::cEulerOrder::C_EULER_ORDER_ZYX);
  Eigen::Matrix3d R_0;
  for (unsigned int x = 0; x < 3; x++)
    for (unsigned int y = 0; y < 3; y++)
      R_0(x, y) = R_0_c3(x, y);

  const Eigen::Matrix3d R = R_delta * R_0;

  double sy = std::hypot(R(0, 0), R(1, 0));
  double roll_x, pitch_y, yaw_z;
  constexpr double eps = 1e-9;

  if (sy > eps) {
    roll_x = std::atan2(R(2, 1), R(2, 2));
    pitch_y = std::atan2(-R(2, 0), sy);
    yaw_z = std::atan2(R(1, 0), R(0, 0));
  } else {
    roll_x = std::atan2(-R(1, 2), R(1, 1));
    pitch_y = std::atan2(-R(2, 0), sy);
    yaw_z = 0.0;
  }
  // End of AI code

  face.translate = cMatrix3d(R_delta) * (face.translate - c_i) + c_s;
  face.rotate = {roll_x, pitch_y, yaw_z};
}

PrimoOptimizer::PrimoOptimizer(PriMoMesh &mesh) : mesh(mesh) {}

double PrimoOptimizer::Step() {
  // Use BFS from the constraint faces
  std::vector<bool> visited(mesh.faces.size(), false);

  std::queue<unsigned int> queue;

  double error = 0.0f;

  for (unsigned int i = 0; i < mesh.faces.size(); i++) {
    if (mesh.faces[i].isConstrain) {
      queue.push(i);
    }
  }

  while (!queue.empty()) {
    unsigned int faceIdx = queue.front();
    auto &face = mesh.faces[faceIdx];
    queue.pop();

    if (visited[faceIdx])
      continue;

    auto es = GetEdges(mesh, faceIdx);

    if (!face.isConstrain) {
      cVector3d r0 = face.rotate;
      cVector3d t0 = face.translate;
      double e = 0.0f;
      LocalOptimize(faceIdx);

      auto dt = face.translate - t0;
      auto dr = face.rotate - r0;

      e = dt.dot(dt) + dr.dot(dr);
      error += e;
    }

    for (auto eid : es) {
      auto &e_i = mesh.edges[eid];      // Corresponding to f_i
      auto &e_j = mesh.edges[e_i.pair]; // Corresponding to f_j
      unsigned int f_j = e_j.face;

      queue.push(f_j);
    }

    visited[faceIdx] = true;
  }

  return error;
}

std::array<chai3d::cVector3d, 4>
PriMoMesh::GetPrismFace(unsigned int edgeIdx) const {
  auto &e1 = edges[edgeIdx];
  auto &e2 = edges[e1.next];
  auto &v1 = verts[e1.source];
  auto &v2 = verts[e2.source];
  auto &n1 = v1.normal;
  auto &n2 = v2.normal;
  auto &face = faces[e1.face];

  chai3d::cVector3d v00_rest = v1.pos + n1 * v1.trude / 2.0f;
  chai3d::cVector3d v10_rest = v2.pos + n2 * v2.trude / 2.0f;
  chai3d::cVector3d v01_rest = v1.pos - n1 * v1.trude / 2.0f;
  chai3d::cVector3d v11_rest = v2.pos - n2 * v2.trude / 2.0f;

  return {
      GetDeformedLocalPos(v00_rest, e1.face), // top left
      GetDeformedLocalPos(v10_rest, e1.face), // top right
      GetDeformedLocalPos(v01_rest, e1.face), // bot left
      GetDeformedLocalPos(v11_rest, e1.face)  // bot right
  };
}

chai3d::cVector3d
PriMoMesh::GetDeformedFaceCentroid(unsigned int faceIdx) const {
  return GetDeformedLocalPos(faces[faceIdx].centroid, faceIdx);
}

chai3d::cVector3d
PriMoMesh::GetDeformedLocalVec(const chai3d::cVector3d &restPos,
                               unsigned int faceIdx) const {
  auto &face = faces[faceIdx];

  chai3d::cMatrix3d rotMat =
      chai3d::cRotEulerRad(face.rotate(2), face.rotate(1), face.rotate(0),
                           chai3d::cEulerOrder::C_EULER_ORDER_ZYX);

  return rotMat * restPos;
}

chai3d::cVector3d
PriMoMesh::GetDeformedLocalPos(const chai3d::cVector3d &restPos,
                               unsigned int faceIdx) const {
  auto &face = faces[faceIdx];

  auto p = GetDeformedLocalVec(restPos, faceIdx);
  return p + face.translate;
}

NaivePrimoOptimizer::NaivePrimoOptimizer(PriMoMesh &mesh) : mesh(mesh) {}

double NaivePrimoOptimizer::Step() {
  // Use BFS from the constraint faces
  std::vector<bool> visited(mesh.faces.size(), false);

  std::queue<unsigned int> queue;

  double error = 0.0f;

  for (unsigned int i = 0; i < mesh.faces.size(); i++) {
    if (mesh.faces[i].isConstrain) {
      queue.push(i);
    }
  }

  while (!queue.empty()) {
    unsigned int faceIdx = queue.front();
    queue.pop();

    if (visited[faceIdx])
      continue;

    auto faces = GetIncidentFaces(mesh, faceIdx);
    auto &face = mesh.faces[faceIdx];

    cVector3d t0 = face.translate;
    cVector3d r0 = face.rotate;

    if (!face.isConstrain) {
      face.translate = {0.0f, 0.0f, 0.0f};
      face.rotate = {0.0f, 0.0f, 0.0f};
    }

    if (faces.size() > 0) {
      for (auto &incidentFace : faces) {
        if (!face.isConstrain) {
          face.translate += mesh.faces[incidentFace].translate;
          face.rotate += mesh.faces[incidentFace].rotate;
        }

        queue.push(incidentFace);
      }

      if (!face.isConstrain) {
        face.translate /= faces.size();
        face.rotate /= faces.size();
      }

      auto dt = face.translate - t0;
      auto dr = face.rotate - r0;

      double e = dt.dot(dt) + dr.dot(dr);

      error += e;
    }

    visited[faceIdx] = true;
  }

  return error;
}
}; // namespace MyStuff
