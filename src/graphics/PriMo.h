#pragma once

#include "HalfEdge.h"
#include "math/CVector3d.h"
#include <mutex>
#include <set>
#include <vector>

using chai3d::cMatrix3d;
using chai3d::cVector3d;

namespace MyStuff {

struct PriMo_Vertex : public HE_Vertex {
  float trude = 0.1f; // In/Extrude amount
  cVector3d normal;
};

struct PriMo_Edge : public HE_Edge {
  double weight = 1.0f;
};

struct PriMo_Face : public HE_Face {
  bool isConstrain = false;

  double area = 1.0f;

  double stiffness = 1e-1;

  // Mesh-local pose: rotate about the origin, then translate.
  cVector3d translate;
  cVector3d rotate;

  cVector3d centroid;
  cVector3d normal;
};

class PriMoMesh : public HE_Mesh<PriMo_Vertex, PriMo_Edge, PriMo_Face> {
public:
  PriMoMesh() = default;

  PriMoMesh(BasicHEMesh &heMesh);

  void ToChai3DMesh(chai3d::cMesh &c3Mesh, float toolRadius);

  void UpdateChai3DMesh(chai3d::cMesh &c3Mesh, float toolRadius,
                        bool stitch = false);

  /**
   * Helper function to get the 4 points on the prism faces.
   */
  std::array<chai3d::cVector3d, 4> GetPrismFace(unsigned int edgeIdx) const;

  /**
   * Get the deformed vector local on faceIdx.
   *
   * @param restPos - the vector at rest pose.
   * @return the deformed vector.
   */
  chai3d::cVector3d GetDeformedLocalVec(const chai3d::cVector3d &restPos,
                                        unsigned int faceIdx) const;

  /**
   * Get the deformed point local on faceIdx.
   *
   * @param restPos - the point at rest pose.
   * @return the deformed point.
   */
  chai3d::cVector3d GetDeformedLocalPos(const chai3d::cVector3d &restPos,
                                        unsigned int faceIdx) const;

  /**
   * Create a chai3d mesh to display the prisms.
   *
   * @param c3Mesh chai3d mesh output.
   */
  void GetPrismMesh(chai3d::cMesh &c3Mesh) const;

  /**
   * Return deformed face centroid.
   *
   * @param faceIdx ....
   */
  chai3d::cVector3d GetDeformedFaceCentroid(unsigned int faceIdx) const;

  void SubdivideFaces(std::set<unsigned int> &);

  void SubdivideFaceWithCentroid(unsigned int faceIdx);

  void AdaptiveSubdivide();

  void CalculateVertexNormals();

  float GetLocalEnergy(unsigned int fid) const;

private:
  std::vector<unsigned int> GetFaceCount(std::set<unsigned int> &tbd) const;

  unsigned int InsertMidPoint(unsigned int eid);

  unsigned int HandleBorderFace(unsigned int fid, unsigned int eid);

  unsigned int HandleGrey(unsigned int eid);

  unsigned int HandleWhite(std::vector<unsigned int> &count,
                           std::vector<unsigned int> &visited, unsigned int fid,
                           unsigned int eid);

  void CalculateWeight(unsigned int eid);

public:
  bool subdivided = false;
};

/**
 * Transform vanilla Half edge mesh to PriMoMesh.
 *
 * Add necessary edges, vertices, and faces for PriMo.
 */
// PriMoMesh fromHEMesh(BasicHEMesh &heMesh);

// chai3d::cMesh fromPriMoMesh(const PriMoMesh &primoMesh);

// void Primo2Chai3DMesh(const PriMoMesh &primoMesh, chai3d::cMesh &c3Mesh);

/**
 * Calculate vertex normals for all vertices at rest position.
 *
 * REST POSITION.
 */
// void GetVertexNormals(PriMoMesh &mesh);

// void optimizePriMo(PriMoMesh &mesh);

class Deformer {
public:
  virtual double Step() = 0;
};

class NaivePrimoOptimizer : public Deformer {
public:
  NaivePrimoOptimizer(PriMoMesh &mesh);

  double Step() override;

public:
  PriMoMesh &mesh;
};

class PrimoOptimizer : public Deformer {
public:
  PrimoOptimizer(PriMoMesh &mesh);

  double Step() override;

  void LocalOptimize(unsigned int faceIdx);

  struct PatchTransform {
    cMatrix3d rotation = chai3d::cIdentity3d();
    cVector3d offset{0.0, 0.0, 0.0};
  };

  void GlobalOptimize();

  // Fit a shared offset for all supplied faces at fixed rotations.
  PatchTransform
  FindOptimalPatchTranslation(const std::set<unsigned int> &faceIndices) const;

  // Fit the supplied constrained faces. Apply as rotation * p + offset.
  PatchTransform
  FindOptimalPatchTransform(const std::set<unsigned int> &faceIndices) const;

private:
  PatchTransform FitPatch(const std::set<unsigned int> &faceIndices,
                          bool fitRotation) const;


public:
  unsigned int stepsPerFrame = 100;

  PriMoMesh &mesh;
};
}; // namespace MyStuff
