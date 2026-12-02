#include "PriMo.h"
#include "Eigen/src/Core/Matrix.h"
#include "collisions/CGenericCollision.h"
#include "graphics/HalfEdge.h"
#include "math/CMatrix3d.h"
#include "math/CVector3d.h"
#include <cmath>
#include <iostream>
#include <queue>

namespace MyStuff {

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

PriMoMesh::PriMoMesh(BasicHEMesh &heMesh) {
  verts.assign(heMesh.verts.size(), {});

  for (unsigned int i = 0; i < heMesh.verts.size(); i++) {
    verts[i].pos = heMesh.verts[i].pos;
    verts[i].edge = heMesh.verts[i].edge;
    verts[i].normal = {0.0f, 0.0f, 0.0f};
  }

  edges = heMesh.edges;

  faces.assign(heMesh.faces.size(), {});

  for (unsigned int i = 0; i < heMesh.faces.size(); i++) {
    faces[i].edge = heMesh.faces[i].edge;
    faces[i].translate = {0.0f, 0.0f, 0.0f};
    faces[i].rotate = {0.0f, 0.0f, 0.0f};

    // TODO: calculate the weight
    faces[i].weight = 1.0f;
  }

  CalculateVertexNormals();
}

void PriMoMesh::ToChai3DMesh(chai3d::cMesh &c3Mesh) {
  c3Mesh.clear();

  size_t nVerts = faces.size() * 3;
  size_t nTriangles = faces.size();

  c3Mesh.m_vertices->newVertices(nVerts);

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

    c3Mesh.m_triangles->newTriangle(i * 3, i * 3 + 1, i * 3 + 2);
  }

  c3Mesh.computeAllNormals();
}

void PriMoMesh::UpdateChai3DMesh(chai3d::cMesh &c3Mesh, bool stitch) {
  size_t nVerts = faces.size() * 3;
  size_t nTriangles = faces.size();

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
          auto& e = edges[e_curr];
          auto &v = verts[e.source];
          auto next_id = edges[e.pair].next;

          avg += GetDeformedLocalPos(v.pos, e.face);
          count++;
          stitched[c3_vid] = true;

          e_curr = next_id;
        } while (e_curr != e_0);

        avg /= count;

        do {
          auto& e = edges[e_curr];
          auto &v = verts[e.source];
          auto next_id = edges[e.pair].next;

          c3Mesh.m_vertices->setLocalPos(c3_vid, avg);
          c3Mesh.m_vertices->setColor(c3_vid, 0.1f, 0.7f, 0.1f);

          e_curr = next_id;
        } while (e_curr != e_0);
      }
    }
  }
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
      c3Mesh.m_vertices->setColor(i * 3 + j, 0.1f, 0.5f, 0.2f, 0.1f);

      // Intrude
      c3Mesh.m_vertices->setLocalPos(nFaces * 3 + i * 3 + j, ip);
      c3Mesh.m_vertices->setColor(nFaces * 3 + i * 3 + j, 0.5f, 0.1f, 0.4f,
                                  0.3f);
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
    double w_ij = pair_face.weight;

    // Prism face on this face
    auto a = mesh.GetPrismFace(eid);
    // Prism face on neighboring face
    auto b = mesh.GetPrismFace(edge.pair);
    b = {b[1], b[0], b[3], b[2]}; // reorder so that b0 <-> a0
                                  // b1 <-> a1 and so on
    std::array<cVector3d, 4> c{a[0] - b[0], a[1] - b[1], a[2] - b[2],
                               a[3] - b[3]};

    float e = L2InnerProduct(c, c);
  }

  for (auto eid : es) {
    auto &edge = mesh.edges[eid];
    auto &pair_edge = mesh.edges[edge.pair];
    auto &pair_face = mesh.faces[pair_edge.face];
    double w_ij = pair_face.weight;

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
    double w_ij = pair_face.weight;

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

  Eigen::Matrix3d R = rotation.toRotationMatrix();

  chai3d::cMatrix3d R_0_c3 =
      chai3d::cRotEulerRad(face.rotate(2), face.rotate(1), face.rotate(0),
                           chai3d::cEulerOrder::C_EULER_ORDER_ZYX);
  Eigen::Matrix3d R_0;
  for (unsigned int x = 0; x < 3; x++)
    for (unsigned int y = 0; y < 3; y++)
      R_0(x, y) = R_0_c3(x, y);

  R = R * R_0;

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

  cVector3d T_0 = face.translate;
  cVector3d T_1 = T_0 + c_s - c_i;

  face.translate = T_1;
  face.rotate = {roll_x, pitch_y, yaw_z};
}

PrimoOptimizer::PrimoOptimizer(PriMoMesh &mesh) : mesh(mesh) {
  mesh.CalculateVertexNormals();
}

void PrimoOptimizer::Step() {
  // Use BFS from the constraint faces
  std::vector<bool> visited(mesh.faces.size(), false);

  std::queue<unsigned int> queue;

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

    for (auto eid : es) {
      auto &e_i = mesh.edges[eid];      // Corresponding to f_i
      auto &e_j = mesh.edges[e_i.pair]; // Corresponding to f_j
      unsigned int f_j = e_j.face;

      queue.push(f_j);
    }

    if (!face.isConstrain) {
      LocalOptimize(faceIdx);
      // LocalOptimize(faceIdx);
      // LocalOptimize(faceIdx);
      // LocalOptimize(faceIdx);
      // LocalOptimize(faceIdx);
    }

    visited[faceIdx] = true;
  }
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
PriMoMesh::GetDeformedLocalVec(const chai3d::cVector3d &restPos,
                               unsigned int faceIdx) const {
  auto &face = faces[faceIdx];
  auto es = GetEdges(*this, faceIdx);

  chai3d::cMatrix3d rotMat =
      chai3d::cRotEulerRad(face.rotate(2), face.rotate(1), face.rotate(0),
                           chai3d::cEulerOrder::C_EULER_ORDER_ZYX);

  chai3d::cVector3d centroid{0.0f, 0.0f, 0.0f};
  for (auto eid : es) {
    auto &edge = edges[eid];
    auto &vert = verts[edge.source];

    centroid += vert.pos;
  }
  centroid /= 3.0f;

  return rotMat * (restPos - centroid) + centroid;
}

chai3d::cVector3d
PriMoMesh::GetDeformedLocalPos(const chai3d::cVector3d &restPos,
                               unsigned int faceIdx) const {
  auto &face = faces[faceIdx];

  auto p = GetDeformedLocalVec(restPos, faceIdx);
  return p + face.translate;
}

double PrimoOptimizer::L2InnerProduct(std::array<cVector3d, 4> a,
                                      std::array<cVector3d, 4> b) const {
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

double PrimoOptimizer::L2InnerProduct(const std::array<double, 4> &a,
                                      const std::array<double, 4> &b) const {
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

NaivePrimoOptimizer::NaivePrimoOptimizer(PriMoMesh &mesh) : mesh(mesh) {}

void NaivePrimoOptimizer::Step() {
  // Use BFS from the constraint faces
  std::vector<bool> visited(mesh.faces.size(), false);

  std::queue<unsigned int> queue;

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
    }

    visited[faceIdx] = true;
  }
}

}; // namespace MyStuff
