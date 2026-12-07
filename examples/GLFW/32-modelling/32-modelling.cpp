//==============================================================================
/*
    Software License Agreement (BSD License)
    Copyright (c) 2003-2024, CHAI3D
    (www.chai3d.org)

    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions
    are met:

    * Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

    * Redistributions in binary form must reproduce the above
    copyright notice, this list of conditions and the following
    disclaimer in the documentation and/or other materials provided
    with the distribution.

    * Neither the name of CHAI3D nor the names of its contributors may
    be used to endorse or promote products derived from this software
    without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
    FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
    COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
    INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
    BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
    LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
    CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
    LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
    ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.

    \author    <http://www.chai3d.org>
    \author    Francois Conti
    \version   3.3.0
*/
//==============================================================================

//------------------------------------------------------------------------------
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "chai3d.h"
#include "collisions/CCollisionAABB.h"
#include "collisions/CCollisionAABBBox.h"
#include "display/CCamera.h"
#include "graphics/COpenGLHeaders.h"
#include "graphics/PriMo.h"
#include "imgui.h"
#include "math/CMaths.h"
#include "math/CMatrix3d.h"
#include "math/CVector3d.h"
//------------------------------------------------------------------------------
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <mutex>
#include <ostream>
#include <set>
#include <vector>

#include "graphics/HalfEdge.h"
#include "world/CMultiMesh.h"
//------------------------------------------------------------------------------
using namespace chai3d;
using namespace std;
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// GENERAL SETTINGS
//------------------------------------------------------------------------------

// convert to resource path
#define RESOURCE_PATH(p) (const char *)((resourceRoot + string(p)).c_str())

// stereo Mode
/*
    C_STEREO_DISABLED:            Stereo is disabled
    C_STEREO_ACTIVE:              Active stereo for OpenGL NVDIA QUADRO cards
    C_STEREO_PASSIVE_LEFT_RIGHT:  Passive stereo where L/R images are rendered
   next to each other C_STEREO_PASSIVE_TOP_BOTTOM:  Passive stereo where L/R
   images are rendered above each other
*/
cStereoMode stereoMode = C_STEREO_DISABLED;

// fullscreen mode
bool fullscreen = false;

// mirrored display
bool mirroredDisplay = false;

bool show_demo_window = true;

//------------------------------------------------------------------------------
// DECLARED VARIABLES
//------------------------------------------------------------------------------

// a world that contains all objects of the virtual environment
cWorld *world;

// a camera to render the world in the window display
cCamera *camera;

// a viewport to display the scene viewed by the camera
cViewport *viewport = nullptr;

// a light source to illuminate the objects in the world
cSpotLight *light;

// a haptic device handler
cHapticDeviceHandler *handler;

// a pointer to the current haptic device
cGenericHapticDevicePtr hapticDevice;

// a virtual tool representing the haptic device in the scene
cToolCursor *tool;

// a colored background
cBackground *background;

// a font for rendering text
cFontPtr font;
// a label to display the rate [Hz] at which the simulation is running
cLabel *labelRates;

// a label to describe application
// cLabel *labelDescription;

// a flag that indicates if the haptic simulation is currently running
bool simulationRunning = false;

// a flag that indicates if the haptic simulation has terminated
bool simulationFinished = true;

// a frequency counter to measure the simulation graphic rate
cFrequencyCounter freqCounterGraphics;

// a frequency counter to measure the simulation haptic rate
cFrequencyCounter freqCounterHaptics;

// haptic thread
cThread *hapticsThread;

// a handle to window display context
GLFWwindow *window = nullptr;

// current size of GLFW window
int windowW = 0;
int windowH = 0;

// current size of GLFW framebuffer
int framebufferW = 0;
int framebufferH = 0;

// swap interval for the display context (vertical synchronization)
int swapInterval = 1;

// root resource path
string resourceRoot;

// My stuff

// a virtual mesh like object
// cMultiMesh *objectMM;
// cMesh *object;
// For deformation calculation
MyStuff::PriMoMesh primoMesh;
MyStuff::PrimoOptimizer optimizer(primoMesh);

// Only for rendering purposes
chai3d::cMesh *myMesh;
chai3d::cMesh *prismMesh;
std::mutex updating;

constexpr double patchSpringGain = 5.0;
float patchForceMultiplier = 1.0f;
std::mutex patchDragMutex;
cVector3d patchDragCursor{0.0, 0.0, 0.0};
cVector3d patchDragForce{0.0, 0.0, 0.0};
bool patchDragHeld = false;

float trudeSensitivity = 0.1f;
float stiffnessSensitivity = 0.1f;

constexpr float stiffnessMax = 10.0f;
constexpr float stiffnessMin = 0.5f;

// int faceIdx = 0;
int stepsPerFrame = 1;

bool doDeform = false;
bool doSubdivide = false;

bool showMesh = true;
bool showPrisms = false;
bool stitch = false;

double error = 0.0f;
constexpr double Epsilon = 1e-6;

chai3d::cVector3d objectTranslation;
chai3d::cVector3d objectRotation{0.0, 0.0, -0.4};

std::set<unsigned int> selectedTrianglesIndices, hoveredTrianglesIndices;

cColorf selectColor, unselectColor, hoverColor, constrainColor;

// My temporary stuff
// chai3d::cVector3d faceTranslation;
// chai3d::cVector3d faceRotation;

// My functions

void MyImGuiControlPanel() {
  // 1. Show the big demo window (Most of the sample code is in
  // ImGui::ShowDemoWindow()! You can browse its code to learn more about Dear
  // ImGui!).
  // if (show_demo_window)
  //   ImGui::ShowDemoWindow(&show_demo_window);

  constexpr double tMin = -2.0f;
  constexpr double tMax = 2.0f;
  constexpr double rMin = -3.14f;
  constexpr double rMax = 3.14f;

  ImGui::Begin("Object & face controls");

  ImGui::SliderScalarN("Obj translation", ImGuiDataType_Double,
                       &objectTranslation(0), 3, &tMin, &tMax, "%.3f");
  ImGui::SliderScalarN("Obj rotation", ImGuiDataType_Double, &objectRotation(0),
                       3, &rMin, &rMax, "%.3f");

  ImGui::Checkbox("Optimize every frame", &doDeform);

  if (!doDeform) {
    if (ImGui::Button("BFS optimize local faces")) {
      optimizer.Step();
    }

    if (ImGui::Button("Patch optimize - optimize selected faces")) {
      optimizer.PatchOptimize(selectedTrianglesIndices);
    }

    if (ImGui::Button("Hierarchical optimize")) {
      optimizer.HierarchicalOptimze();
    }

    // if (ImGui::Button("Local optimize face")) {
    // optimizer.LocalOptimize(faceIdx);
    // }
  } else {
    ImGui::SliderInt("Steps per frame", &stepsPerFrame, 1, 10);
  }

  ImGui::Checkbox("Adaptive subdivide", &doSubdivide);
  ImGui::Checkbox("Show mesh", &showMesh);
  ImGui::Checkbox("Show prisms", &showPrisms);
  ImGui::Checkbox("Stitch", &stitch);
  ImGui::SliderFloat("Haptic force multiplier", &patchForceMultiplier, 0.0f,
                     4.0f, "%.2fx", ImGuiSliderFlags_AlwaysClamp);

  ImGui::SliderFloat("Trude sensitivity", &trudeSensitivity, 0.0f, 1.0f,
                     "%.2fx", ImGuiSliderFlags_AlwaysClamp);

  ImGui::SliderFloat("Stiffness sensitivity", &stiffnessSensitivity, 0.0f, 1.0f,
                     "%.2fx", ImGuiSliderFlags_AlwaysClamp);

  if (ImGui::Button("Constrain selected faces")) {
    for (auto faceIdx : selectedTrianglesIndices) {
      primoMesh.faces[faceIdx].isConstrain = true;
    }
  }

  if (ImGui::Button("Unconstrain selected faces")) {
    for (auto faceIdx : selectedTrianglesIndices) {
      primoMesh.faces[faceIdx].isConstrain = false;
    }
  }

  if (ImGui::Button("Subdivide selected faces")) {
    primoMesh.SubdivideFaces(selectedTrianglesIndices);
  }

  if (selectedTrianglesIndices.size() > 0) {
    ImGui::SliderScalarN(
        "Face translation", ImGuiDataType_Double,
        &primoMesh.faces[(*selectedTrianglesIndices.begin())].translate, 3,
        &tMin, &tMax, "%.3f");
    ImGui::SliderScalarN(
        "Face rotation", ImGuiDataType_Double,
        &primoMesh.faces[(*selectedTrianglesIndices.begin())].rotate, 3, &rMin,
        &rMax, "%.3f");
  }

  ImGui::End();

  ImGui::Begin("Inspector");

  ImGui::Text("Selected face: %d", (*selectedTrianglesIndices.begin()));
  if (!selectedTrianglesIndices.empty()) {
    auto fid = (*selectedTrianglesIndices.begin());
    float energy = primoMesh.GetLocalEnergy(fid);
    ImGui::Text("Face energy: %.10f", energy);
    ImGui::Text(
        "Trude: %.3f",
        primoMesh.verts[primoMesh.edges[primoMesh.faces[fid].edge].source]
            .trude);
  }
  ImGui::Text("Current error: %.10f", error);

  for (unsigned int i = 0; i < optimizer.restNodes.size(); i++) {
    auto &node = optimizer.restNodes[i];
    char buf[64];
    snprintf(buf, sizeof(buf), "Select face #%d##my_btn", i);

    ImGui::Text("[%d]: %d-%d %d-%d", i, node.begin, node.end, node.left,
                node.right);

    if (ImGui::Button(buf)) {
      selectedTrianglesIndices.clear();

      for (int j = node.begin; j < node.end; j++) {
        selectedTrianglesIndices.insert(j);
      }
    }
  }

  ImGui::End();

  // ImGui::Begin("Obj inspection");
  //
  // for (unsigned int i = 0; i < myMesh->m_vertices->getNumElements(); i++) {
  //   auto pos = myMesh->m_vertices->getLocalPos(i);
  //   ImGui::Text("[%d]: %.3f %.3f %.3f", i, pos(0), pos(1), pos(2));
  // }
  //
  // ImGui::End();
  //
  // ImGui::Begin("Tool inspector");
  //
  // auto tool_pos = tool->getDeviceGlobalPos();
  //
  // ImGui::Text("Tool pos: %.3f, %.3f, %.3f", tool_pos(0), tool_pos(1),
  //             tool_pos(2));
  //
  // ImGui::End();
}

//------------------------------------------------------------------------------
// DECLARED FUNCTIONS
//------------------------------------------------------------------------------

// callback when the window is resized
void onWindowSizeCallback(GLFWwindow *a_window, int a_width, int a_height);

// callback when the window framebuffer is resized
void onFrameBufferSizeCallback(GLFWwindow *a_window, int a_width, int a_height);

// callback when an error GLFW occurs
void onErrorCallback(int a_error, const char *a_description);

// callback when a key is pressed
void onKeyCallback(GLFWwindow *a_window, int a_key, int a_scancode,
                   int a_action, int a_mods);

// callback when window content scaling is modified
void onWindowContentScaleCallback(GLFWwindow *a_window, float a_xscale,
                                  float a_yscale);

// callback to handle mouse click
void onMouseButtonCallback(GLFWwindow *a_window, int a_button, int a_action,
                           int a_mods);

// this function renders the scene
void renderGraphics(void);

void processInput(void);

// this function contains the main haptics simulation loop
void renderHaptics(void);

// this function closes the application
void close(void);

int main(int argc, char *argv[]) {
  //--------------------------------------------------------------------------
  // INITIALIZATION
  //--------------------------------------------------------------------------

  cout << endl;
  cout << "-----------------------------------" << endl;
  cout << "CHAI3D" << endl;
  cout << "Demo: 32-modelling" << endl;
  cout << "Copyright 2026" << endl;
  cout << "-----------------------------------" << endl << endl << endl;
  cout << "Keyboard Options:" << endl << endl;
  cout << "[1] - Wireframe (ON/OFF)" << endl;
  cout << "[f] - Enable/Disable full screen mode" << endl;
  cout << "[m] - Enable/Disable vertical mirroring" << endl;
  cout << "[q] - Exit application" << endl;
  cout << endl << endl;

  // parse first arg to try and locate resources
  resourceRoot =
      string(argv[0]).substr(0, string(argv[0]).find_last_of("/\\") + 1);

  //--------------------------------------------------------------------------
  // OPEN GL - WINDOW DISPLAY
  //--------------------------------------------------------------------------

  // initialize GLFW library
  if (!glfwInit()) {
    cout << "failed initialization" << endl;
    cSleepMs(1000);
    return 1;
  }

  // set GLFW error callback
  glfwSetErrorCallback(onErrorCallback);

  // compute desired size of window
  const GLFWvidmode *mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
  windowW = 0.8 * mode->height;
  windowH = 0.5 * mode->height;
  int x = 0.5 * (mode->width - windowW);
  int y = 0.5 * (mode->height - windowH);

  // set OpenGL version
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);

  // enable double buffering
  glfwWindowHint(GLFW_DOUBLEBUFFER, GLFW_TRUE);

  // set the desired number of samples to use for multisampling
  glfwWindowHint(GLFW_SAMPLES, 4);

  // specify that window should be resized based on monitor content scale
  glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);

  // set active stereo mode
  if (stereoMode == C_STEREO_ACTIVE) {
    glfwWindowHint(GLFW_STEREO, GL_TRUE);
  } else {
    glfwWindowHint(GLFW_STEREO, GL_FALSE);
  }

  float main_scale =
      ImGui_ImplGlfw_GetContentScaleForMonitor(glfwGetPrimaryMonitor());

  // create display context
  window = glfwCreateWindow(windowW, windowH, "CHAI3D", NULL, NULL);
  if (!window) {
    cout << "failed to create window" << endl;
    cSleepMs(1000);
    glfwTerminate();
    return 1;
  }

  // set GLFW key callback
  glfwSetKeyCallback(window, onKeyCallback);

  // set GLFW window size callback
  glfwSetWindowSizeCallback(window, onWindowSizeCallback);

  // set GLFW framebuffer size callback
  glfwSetFramebufferSizeCallback(window, onFrameBufferSizeCallback);

  // set GLFW window content scaling callback
  glfwSetWindowContentScaleCallback(window, onWindowContentScaleCallback);

  // set GLFW mouse button callback
  glfwSetMouseButtonCallback(window, onMouseButtonCallback);

  // get width and height of window
  glfwGetFramebufferSize(window, &framebufferW, &framebufferH);

  // set position of window
  glfwSetWindowPos(window, x, y);

  // set window size
  glfwSetWindowSize(window, windowW, windowH);

  // set GLFW current display context
  glfwMakeContextCurrent(window);

  // set GLFW swap interval for the current display context
  glfwSwapInterval(swapInterval);

#ifdef GLEW_VERSION
  // initialize GLEW library
  if (glewInit() != GLEW_OK) {
    cout << "failed to initialize GLEW library" << endl;
    glfwTerminate();
    return 1;
  }
#endif

  //--------------------------------------------------------------------------
  // ImGui
  //--------------------------------------------------------------------------

  // Setup Dear ImGui context
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO &io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;

  // Setup Dear ImGui style
  ImGuiStyle &style = ImGui::GetStyle();
  ImGui::StyleColorsDark();
  // ImGui::StyleColorsLight();
  // style.FontSizeBase = 16.0f;           // Default to 13.0f when unspecified,
  // which allows crisp legacy font for non-4K screens.
  style.FrameRounding = 3.0f;
  style.GrabRounding = 3.0f;

  // Setup scaling
  style.ScaleAllSizes(
      main_scale); // Bake a fixed style scale. (until we have a solution for
                   // dynamic style scaling, changing this requires resetting
                   // Style + calling this again)
  style.FontScaleDpi =
      main_scale; // Set initial font scale. (in docking branch: using
                  // io.ConfigDpiScaleFonts=true automatically overrides this
                  // for every window depending on the current monitor)

  // Setup Platform/Renderer backends
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  const char *glsl_version = nullptr;
  ImGui_ImplOpenGL3_Init(glsl_version);

  // std::cout << "GLFL version: " << glsl_version << std::endl;
  std::cout << "GLSL version: " << (glsl_version ? glsl_version : "default")
            << std::endl;

  bool show_another_window = false;
  ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);

  //--------------------------------------------------------------------------
  // WORLD - CAMERA - LIGHTING
  //--------------------------------------------------------------------------

  // create a new world.
  world = new cWorld();

  // set the background color of the environment
  world->m_backgroundColor.setBlack();

  // create a camera and insert it into the virtual world
  camera = new cCamera(world);
  world->addChild(camera);

  // position and orient the camera
  camera->set(cVector3d(4.0, 0.0, 0.0),  // camera position (eye)
              cVector3d(0.0, 0.0, 0.0),  // lookat position (target)
              cVector3d(0.0, 0.0, 1.0)); // direction of the (up) vector

  // set the near and far clipping planes of the camera
  // anything in front or behind these clipping planes will not be rendered
  camera->setClippingPlanes(0.01, 10.0);

  // set stereo mode
  camera->setStereoMode(stereoMode);

  // set stereo eye separation and focal length (applies only if stereo is
  // enabled)
  camera->setStereoEyeSeparation(1.3);
  camera->setStereoFocalLength(3.0);

  // set vertical mirrored display mode
  camera->setMirrorVertical(mirroredDisplay);

  // create a light source
  light = new cSpotLight(world);

  // attach light to camera
  camera->addChild(light);

  // enable light source
  light->setEnabled(true);

  // position the light source
  light->setLocalPos(0.0, 0.5, 0.0);

  // define the direction of the light beam
  light->setDir(-3.0, -0.5, 0.0);

  // enable this light source to generate shadows
  light->setShadowMapEnabled(true);

  // set the resolution of the shadow map
  light->m_shadowMap->setQualityLow();
  // light->m_shadowMap->setQualityMedium();

  // set light cone half angle
  light->setCutOffAngleDeg(20);

  //--------------------------------------------------------------------------
  // HAPTIC DEVICES / TOOLS
  //--------------------------------------------------------------------------

  // create a haptic device handler
  handler = new cHapticDeviceHandler();

  // get access to the first available haptic device found
  handler->getDevice(hapticDevice, 0);

  // retrieve information about the current haptic device
  cHapticDeviceInfo hapticDeviceInfo = hapticDevice->getSpecifications();

  // if the device has a gripper, enable the gripper to simulate a user switch
  hapticDevice->setEnableGripperUserSwitch(true);

  // create a tool (cursor) and insert into the world
  tool = new cToolCursor(world);
  world->addChild(tool);

  // connect the haptic device to the virtual tool
  tool->setHapticDevice(hapticDevice);

  // define the radius of the tool (sphere)
  double toolRadius = 0.05;

  // define a radius for the tool
  tool->setRadius(toolRadius);

  // hide the device sphere. only show proxy.
  tool->setShowContactPoints(true, true);

  // create a white cursor
  tool->m_hapticPoint->m_sphereProxy->m_material->setWhite();

  // enable if objects in the scene are going to rotate of translate
  // or possibly collide against the tool. If the environment
  // is entirely static, you can set this parameter to "false"
  tool->enableDynamicObjects(false);

  // map the physical workspace of the haptic device to a larger virtual
  // workspace.
  tool->setWorkspaceRadius(1.0);

  // haptic forces are enabled only if small forces are first sent to the
  // device; this mode avoids the force spike that occurs when the application
  // starts when the tool is located inside an object for instance.
  tool->setWaitForSmallForce(true);

  // start the haptic tool
  tool->start();

  //--------------------------------------------------------------------------
  // CREATE OBJECTS
  //--------------------------------------------------------------------------

  // read the scale factor between the physical workspace of the haptic
  // device and the virtual workspace defined for the tool
  double workspaceScaleFactor = tool->getWorkspaceScaleFactor();

  // stiffness properties
  double maxStiffness =
      hapticDeviceInfo.m_maxLinearStiffness / workspaceScaleFactor;

  // create a virtual mesh
  chai3d::cMultiMesh *objectMM = new cMultiMesh();

  objectMM->m_name = "My multi mesh";

  bool loadSuccess = objectMM->loadFromFile(
      // RESOURCE_PATH("../resources/models/donut/donut.obj"));
      // RESOURCE_PATH("../resources/models/cube/cube.obj"));
      // RESOURCE_PATH("../resources/models/cylinder/cylinder.obj"));

      // NOTE: Bunny has holes, current implementation does not support yet
      // RESOURCE_PATH("../resources/models/bunny/bunny-res4.3ds"));
      RESOURCE_PATH("../resources/models/tooth/tooth.obj"));
  // RESOURCE_PATH("../resources/models/hubble/hubble.3ds"));

  if (!loadSuccess) {
    printf("Error - 3D Model failed to load correctly.\n");
    close();
    return (-1);
  }

  chai3d::cMesh *object = objectMM->getMesh(0);

  // Preprocessing the object
  object->computeBoundaryBox(true);
  double size =
      cSub(object->getBoundaryMax(), object->getBoundaryMin()).length();

  // resize object to screen
  if (size > 0) {
    object->scale(1.5 / size);
  }

  // Load object to PriMo representation
  MyStuff::BasicHEMesh heMesh = MyStuff::fromChai3DMesh(*object);
  primoMesh = MyStuff::PriMoMesh(heMesh);

  optimizer.CreateTree();

  // NOTE: Just checking to make sure converting back from PriMo representation
  // works
  // MyStuff::Primo2Chai3DMesh(primoMesh, myMesh);

  myMesh = new chai3d::cMesh();
  prismMesh = new chai3d::cMesh();

  myMesh->setVertexColor({0.1f, 0.7f, 0.2f});

  // set the position of the object at the center of the world
  myMesh->setLocalPos(0.0, 0.0, 0.0);

  // myMesh->rotateAboutLocalAxisRad({1.0, 0.0, 0.0}, 3.14 / 4.0);
  // myMesh->rotateAboutLocalAxisRad({0.0, 1.0, 0.0}, 3.14 / 4.0);

  // Since we want to see our polygons from both sides, we disable culling.
  myMesh->setUseCulling(false);

  // we indicate that we ware rendering triangles by using specific colors for
  // each of them (see above)
  myMesh->setUseVertexColors(true);

  // add object to world
  world->addChild(myMesh);
  world->addChild(prismMesh);

  unselectColor.setGreen();
  selectColor.setRed();
  hoverColor.setBlue();
  constrainColor.setYellow();

  //--------------------------------------------------------------------------
  // WIDGETS
  //--------------------------------------------------------------------------

  // create a font
  font = NEW_CFONT_CALIBRI_20();

  // create a label to display the haptic and graphic rate of the simulation
  labelRates = new cLabel(font);
  camera->m_frontLayer->addChild(labelRates);

  // create a background
  background = new cBackground();
  camera->m_backLayer->addChild(background);

  // set background color properties
  // set background properties
  background->setCornerColors(
      cColorf(0.44f, 0.44f, 0.88f), cColorf(0.44f, 0.44f, 0.88f),
      cColorf(0.00f, 0.00f, 0.00f), cColorf(0.00f, 0.00f, 0.00f));

  //--------------------------------------------------------------------------
  // VIEWPORT DISPLAY
  //--------------------------------------------------------------------------

  // get content scale factor
  float contentScaleW, contentScaleH;
  glfwGetWindowContentScale(window, &contentScaleW, &contentScaleH);

  // create a viewport to display the scene.
  viewport = new cViewport(camera, contentScaleW, contentScaleH);

  primoMesh.ToChai3DMesh(*myMesh, toolRadius);
  // compute a boundary box
  myMesh->computeBoundaryBox(true);

  // compute collision detection algorithm
  myMesh->createAABBCollisionDetector(toolRadius);

  prismMesh->setWireMode(true);
  prismMesh->setShowEdges(true);
  prismMesh->setEdgeLineWidth(3.0f);
  prismMesh->setUseVertexColors(true);
  prismMesh->setUseMaterial(false);
  prismMesh->setUseTexture(false);

  //--------------------------------------------------------------------------
  // START HAPTIC SIMULATION THREAD
  //--------------------------------------------------------------------------

  // create a thread which starts the main haptics rendering loop
  hapticsThread = new cThread();
  hapticsThread->start(renderHaptics, CTHREAD_PRIORITY_HAPTICS);

  // setup callback when application exits
  atexit(close);

  //--------------------------------------------------------------------------
  // MAIN GRAPHIC LOOP
  //--------------------------------------------------------------------------

  // main graphic loop
  while (!glfwWindowShouldClose(window)) {
    if (doDeform) {
      error = 0.0f;

      for (unsigned int i = 0; i < stepsPerFrame; i++) {
        optimizer.HierarchicalOptimze();
        error += optimizer.Step();
      }

      if (doSubdivide && error < Epsilon) {
        primoMesh.AdaptiveSubdivide();
      }
    }

    updating.lock();
    primoMesh.UpdateChai3DMesh(*myMesh, toolRadius, stitch);
    updating.unlock();

    processInput();

    // render graphics
    renderGraphics();

    // process events
    glfwPollEvents();
  }

  // Cleanup
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();

  // close window
  glfwDestroyWindow(window);

  // terminate GLFW library
  glfwTerminate();

  // exit
  return (0);
}

//------------------------------------------------------------------------------

void onWindowSizeCallback(GLFWwindow *a_window, int a_width, int a_height) {
  // update window size
  windowW = a_width;
  windowH = a_height;

  // render scene
  renderGraphics();
}

//------------------------------------------------------------------------------

void onFrameBufferSizeCallback(GLFWwindow *a_window, int a_width,
                               int a_height) {
  // update frame buffer size
  framebufferW = a_width;
  framebufferH = a_height;
}

//------------------------------------------------------------------------------

void onWindowContentScaleCallback(GLFWwindow *a_window, float a_xscale,
                                  float a_yscale) {
  // update window content scale factor
  viewport->setContentScale(a_xscale, a_yscale);
}

//------------------------------------------------------------------------------

void onErrorCallback(int a_error, const char *a_description) {
  cout << "Error: " << a_description << endl;
}

//------------------------------------------------------------------------------

void onKeyCallback(GLFWwindow *a_window, int a_key, int a_scancode,
                   int a_action, int a_mods) {
  // filter calls that only include a key press
  if ((a_action != GLFW_PRESS) && (a_action != GLFW_REPEAT)) {
    return;
  }

  // option - exit
  else if ((a_key == GLFW_KEY_ESCAPE) || (a_key == GLFW_KEY_Q)) {
    glfwSetWindowShouldClose(a_window, GLFW_TRUE);
  }

  // option - enable/disable wireframe mode
  // else if (a_key == GLFW_KEY_1) {
  //   bool useWireMode = !object->getWireMode();
  //   object->setWireMode(useWireMode);
  //   if (useWireMode)
  //     cout << "> Wire mode enabled  \r";
  //   else
  //     cout << "> Wire mode disabled \r";
  // }

  // option - toggle fullscreen
  else if (a_key == GLFW_KEY_F) {
    // toggle state variable
    fullscreen = !fullscreen;

    // get handle to monitor
    GLFWmonitor *monitor = glfwGetPrimaryMonitor();

    // get information about monitor
    const GLFWvidmode *mode = glfwGetVideoMode(monitor);

    // set fullscreen or window mode
    if (fullscreen) {
      glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height,
                           mode->refreshRate);
    } else {
      int w = 0.8 * mode->height;
      int h = 0.5 * mode->height;
      int x = 0.5 * (mode->width - w);
      int y = 0.5 * (mode->height - h);
      glfwSetWindowMonitor(window, NULL, x, y, w, h, mode->refreshRate);
    }

    // set the desired swap interval and number of samples to use for
    // multisampling
    glfwSwapInterval(swapInterval);
    glfwWindowHint(GLFW_SAMPLES, 4);
  }

  // option - toggle vertical mirroring
  else if (a_key == GLFW_KEY_M) {
    mirroredDisplay = !mirroredDisplay;
    camera->setMirrorVertical(mirroredDisplay);
  }
}

//------------------------------------------------------------------------------

void onMouseButtonCallback(GLFWwindow *a_window, int a_button, int a_action,
                           int a_mods) {
  if (a_button == GLFW_MOUSE_BUTTON_LEFT && a_action == GLFW_PRESS) {
    // store mouse position
    double x, y;
    glfwGetCursorPos(window, &x, &y);

    // detect for any collision between mouse and scene
    cCollisionRecorder recorder;
    cCollisionSettings settings;

    bool hit = camera->selectWorld(x, (windowH - y), windowW, windowH, recorder,
                                   settings);
    if (hit) {
      // create red color
      cColorf color;
      color.setRed();

      // retrieve triangle selected by mouse
      int index = recorder.m_nearestCollision.m_index;
      cTriangleArrayPtr triangles = recorder.m_nearestCollision.m_triangles;

      if (index > -1) {
        if (selectedTrianglesIndices.find(index) ==
            selectedTrianglesIndices.end()) {
          selectedTrianglesIndices.insert(index);
        } else { // hovers
          selectedTrianglesIndices.erase(index);
        }
        // faceIdx = index;
        // get indices to all three vertices
        // unsigned int index0 = triangles->getVertexIndex0(index);
        // unsigned int index1 = triangles->getVertexIndex1(index);
        // unsigned int index2 = triangles->getVertexIndex2(index);

        // for each vertex we attribute the new color;in this example
        // the color is the same for all vertices, but it is of course
        // possible to define a specific color for each vertex
        // triangles->m_vertices->setColor(index0, color);
        // triangles->m_vertices->setColor(index1, color);
        // triangles->m_vertices->setColor(index2, color);
      }
    }
  }
}

//------------------------------------------------------------------------------

void close(void) {
  // stop the simulation
  simulationRunning = false;

  // wait for graphics and haptics loops to terminate
  while (!simulationFinished) {
    cSleepMs(100);
  }

  // close haptic device
  tool->stop();

  // delete resources
  delete hapticsThread;
  delete world;
  delete handler;
}

//------------------------------------------------------------------------------

void processInput(void) {
  static bool lastframe_btn0 = false;
  static bool lastframe_btn1 = false;
  static cVector3d lastDragCursor{0.0, 0.0, 0.0};
  static bool lastframe_btn2 = false;
  static bool lastframe_btn3 = false;
  static bool lastframe_w = false;
  bool button0, button1, button2, button3, buttonw;
  button0 = false;
  button1 = false;
  button2 = false;
  button3 = false;
  buttonw = glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS;

  // Select triangles
  auto touchPoint = tool->getHapticPoint(0);
  hapticDevice->getUserSwitch(0, button0);
  cVector3d dragCursor;
  {
    const std::lock_guard<std::mutex> lock(patchDragMutex);
    button1 = patchDragHeld;
    dragCursor = patchDragCursor;
  }
  hapticDevice->getUserSwitch(2, button2);
  hapticDevice->getUserSwitch(3, button3);

  bool btn0_repeat = button0 && lastframe_btn0 == button0;
  bool btn1_repeat = button1 && lastframe_btn1 == button1;
  bool btn2_repeat = button2 && lastframe_btn2 == button2;
  bool btn3_repeat = button3 && lastframe_btn3 == button3;
  bool w_repeat = buttonw && lastframe_w == buttonw;

  hoveredTrianglesIndices.clear();

  // NOTE: Highlight hovering triangles
  if (touchPoint->isInContact(myMesh)) {
    auto nEvents = touchPoint->getNumCollisionEvents();

    for (unsigned int i = 0; i < nEvents; i++) {
      auto event = touchPoint->getCollisionEvent(i);

      if (event->m_object && event->m_triangles && event->m_index > -1) {
        auto index = event->m_index;

        hoveredTrianglesIndices.insert(index);
      }
    }
  }

  static cVector3d lastCursorPos = tool->getDeviceGlobalPos();

  // for selection box
  static cVector3d dragStart;
  static cVector3d dragEnd;

  myMesh->getCollisionDetector();

  if (button0 && !lastframe_btn0) { // First time pressss
    dragStart = tool->getDeviceGlobalPos();
  } else if (button0 && lastframe_btn0) { // Hold
    // TODO: Render the box
    dragEnd = tool->getDeviceGlobalPos();

    auto T = myMesh->getGlobalTransform();

    chai3d::cCollisionAABBBox selectionBox;
    selectionBox.enclose(dragStart);
    selectionBox.enclose(dragEnd);

    const auto &triangles = myMesh->m_triangles;
    const auto &vertices = myMesh->m_vertices;

    for (unsigned int faceId = 0; faceId < myMesh->getNumTriangles();
         ++faceId) {
      const auto p0 =
          T * vertices->getLocalPos(triangles->getVertexIndex0(faceId));
      const auto p1 =
          T * vertices->getLocalPos(triangles->getVertexIndex1(faceId));
      const auto p2 =
          T * vertices->getLocalPos(triangles->getVertexIndex2(faceId));

      cCollisionAABBBox triangleBounds;
      triangleBounds.enclose(p0);
      triangleBounds.enclose(p1);
      triangleBounds.enclose(p2);

      if (selectionBox.intersect(triangleBounds)) {
        hoveredTrianglesIndices.insert(faceId);
      }
    }
  } else if (!button0 && lastframe_btn0) {
    dragEnd = tool->getDeviceGlobalPos();

    auto T = myMesh->getGlobalTransform();

    chai3d::cCollisionAABBBox selectionBox;
    selectionBox.enclose(dragStart);
    selectionBox.enclose(dragEnd);

    const auto &triangles = myMesh->m_triangles;
    const auto &vertices = myMesh->m_vertices;

    if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) != GLFW_PRESS)
      selectedTrianglesIndices.clear();

    for (unsigned int faceId = 0; faceId < myMesh->getNumTriangles();
         ++faceId) {
      const auto p0 =
          T * vertices->getLocalPos(triangles->getVertexIndex0(faceId));
      const auto p1 =
          T * vertices->getLocalPos(triangles->getVertexIndex1(faceId));
      const auto p2 =
          T * vertices->getLocalPos(triangles->getVertexIndex2(faceId));

      cCollisionAABBBox triangleBounds;
      triangleBounds.enclose(p0);
      triangleBounds.enclose(p1);
      triangleBounds.enclose(p2);

      if (selectionBox.intersect(triangleBounds)) {
        selectedTrianglesIndices.insert(faceId);
      }
    }
  }

  if (button1) { // Move selected faces
    const auto meshRotation = myMesh->getLocalRot();
    if (btn1_repeat) {
      const auto motion =
          cTranspose(meshRotation) * (dragCursor - lastDragCursor);
      for (auto index : selectedTrianglesIndices)
        if (index < primoMesh.faces.size())
          primoMesh.faces[index].translate += motion;
    }
    const auto fit =
        optimizer.FindOptimalPatchTranslation(selectedTrianglesIndices);
    const auto force =
        (patchSpringGain * patchForceMultiplier) * (meshRotation * fit.offset);
    const std::lock_guard<std::mutex> lock(patchDragMutex);
    if (patchDragHeld)
      patchDragForce = force;
  } else if (button2) { // Rotate selected faces
    if (btn2_repeat) {
      // Move the triangles
      cVector3d cursorPos = tool->getDeviceGlobalPos();
      cVector3d dp = cursorPos - lastCursorPos;

      cVector3d rotAngle = dp;

      // Move the triangles
      for (auto index : selectedTrianglesIndices) {
        // NOTE: Old code rotating the graphical mesh
        primoMesh.faces[index].rotate += rotAngle;
      }
    }
  } else if (button3) { // rotate the whole object
    if (btn3_repeat) {
      constexpr double rotationGain = 3.0;
      const auto motion = dragCursor - lastDragCursor;
      // The model's ZXY transform uses component 2 for Z and component 0 for Y.
      objectRotation(2) = std::remainder(
          objectRotation(2) +
              rotationGain * motion.dot(camera->getRightVector()),
          2.0 * C_PI);
      objectRotation(0) = std::remainder(
          objectRotation(0) - rotationGain * motion.dot(camera->getUpVector()),
          2.0 * C_PI);
    }
  }

  if (buttonw && !lastframe_w) { // Adjust weight (trude)
  } else if (buttonw && lastframe_w) {
    cVector3d cursorPos = tool->getDeviceGlobalPos();
    double dp = cursorPos(2) - lastCursorPos(2);

    std::set<unsigned int> updated_vertex;
    for (unsigned int fid : selectedTrianglesIndices) {
      for (unsigned int e : MyStuff::GetEdges(primoMesh, fid)) {
        auto vid = primoMesh.edges[e].source;
        if (updated_vertex.contains(vid))
          continue;
        primoMesh.verts[vid].trude += dp * trudeSensitivity;
        updated_vertex.insert(vid);
      }
    }
  } else if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) { // Adjust stiffness
    // TODO: implement
    cVector3d cursorPos = tool->getDeviceGlobalPos();
    double dp = cursorPos(2) - lastCursorPos(2);

    std::set<unsigned int> updated_vertex;
    for (unsigned int fid : selectedTrianglesIndices) {
      primoMesh.faces[fid].stiffness += dp * stiffnessSensitivity;
      primoMesh.faces[fid].stiffness =
          std::max(0.0, primoMesh.faces[fid].stiffness);
    }
  }

  lastCursorPos = tool->getDeviceGlobalPos();
  lastframe_btn0 = button0;
  lastDragCursor = dragCursor;
  lastframe_btn1 = button1;
  lastframe_btn2 = button2;
  lastframe_btn3 = button3;
  lastframe_w = buttonw;
}

void renderGraphics(void) {
  // sanity check
  if (viewport == nullptr) {
    return;
  }

  static ImGuiDockNodeFlags flags;

  /////////////////////////////////////////////////////////////////////
  // UPDATE WIDGETS
  /////////////////////////////////////////////////////////////////////

  // get width and height of CHAI3D internal rendering buffer
  int displayW = viewport->getDisplayWidth();
  int displayH = viewport->getDisplayHeight();

  // update haptic and graphic rate data
  labelRates->setText(cStr(freqCounterGraphics.getFrequency(), 0) + " Hz / " +
                      cStr(freqCounterHaptics.getFrequency(), 0) + " Hz");

  // update position of label
  labelRates->setLocalPos((int)(0.5 * (displayW - labelRates->getWidth())), 15);

  // update position of label
  // labelDescription->setLocalPos(
  //     (int)(0.5 * (displayW - labelDescription->getWidth())), 40);

  /////////////////////////////////////////////////////////////////////
  // RENDER SCENE
  /////////////////////////////////////////////////////////////////////

  chai3d::cMatrix3d rotMat = chai3d::cRotEulerRad(
      objectRotation(2), objectRotation(1), objectRotation(0),
      chai3d::cEulerOrder::C_EULER_ORDER_ZXY);

  myMesh->setShowEnabled(showMesh);
  if (showMesh) {
    // Update triangle colors
    auto nTriangles = myMesh->getNumTriangles();
    for (unsigned int i = 0; i < nTriangles; i++) {
      auto &triangles = myMesh->m_triangles;

      unsigned int index0 = triangles->getVertexIndex0(i);
      unsigned int index1 = triangles->getVertexIndex1(i);
      unsigned int index2 = triangles->getVertexIndex2(i);

      triangles->m_vertices->setColor(index0, unselectColor);
      triangles->m_vertices->setColor(index1, unselectColor);
      triangles->m_vertices->setColor(index2, unselectColor);

      if (primoMesh.faces[i].isConstrain) {
        triangles->m_vertices->setColor(index0, constrainColor);
        triangles->m_vertices->setColor(index1, constrainColor);
        triangles->m_vertices->setColor(index2, constrainColor);
      }

      if (selectedTrianglesIndices.find(i) != selectedTrianglesIndices.end()) {
        triangles->m_vertices->setColor(index0, selectColor);
        triangles->m_vertices->setColor(index1, selectColor);
        triangles->m_vertices->setColor(index2, selectColor);
      }

      if (hoveredTrianglesIndices.find(i) != hoveredTrianglesIndices.end()) {
        triangles->m_vertices->setColor(index0, hoverColor);
        triangles->m_vertices->setColor(index1, hoverColor);
        triangles->m_vertices->setColor(index2, hoverColor);
      }
    }

    myMesh->setLocalPos(objectTranslation);
    myMesh->setLocalRot(rotMat);
  }

  prismMesh->setShowEnabled(showPrisms);
  if (showPrisms) {
    primoMesh.GetPrismMesh(*prismMesh);

    prismMesh->computeAllEdges();
    prismMesh->setShowEdges(true);

    prismMesh->setLocalPos(objectTranslation);
    prismMesh->setLocalRot(rotMat);
  }

  // update shadow maps (if any)
  world->updateShadowMaps(false, mirroredDisplay);

  // render world
  viewport->renderView(framebufferW, framebufferH);

  // Start the Dear ImGui frame
  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  ImGui::NewFrame();

  // ImGui::DockSpaceOverViewport(0, nullptr, flags);

  MyImGuiControlPanel();

  // Rendering
  ImGui::Render();

  int display_w, display_h;
  glfwGetFramebufferSize(window, &display_w, &display_h);
  glViewport(0, 0, display_w, display_h);
  // glClearColor(clear_color.x * clear_color.w, clear_color.y *
  // clear_color.w,
  //              clear_color.z * clear_color.w, clear_color.w);
  // glClear(GL_COLOR_BUFFER_BIT);
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

  // wait until all GL commands are completed
  glFinish();

  // check for any OpenGL errors
  GLenum error = glGetError();
  if (error != GL_NO_ERROR)
    cout << "Error: " << gluErrorString(error) << endl;

  // swap buffers
  glfwSwapBuffers(window);

  // signal frequency counter
  freqCounterGraphics.signal(1);
}

//------------------------------------------------------------------------------

void renderHaptics(void) {
  // reset clock
  cPrecisionClock clock;
  clock.reset();
  const double maxForce = hapticDevice->getSpecifications().m_maxLinearForce;
  const double maxPatchForce = 0.25 * maxForce;

  // simulation in now running
  simulationRunning = true;
  simulationFinished = false;

  // main haptic simulation loop
  while (simulationRunning) {
    /////////////////////////////////////////////////////////////////////
    // SIMULATION TIME
    /////////////////////////////////////////////////////////////////////

    // stop the simulation clock
    clock.stop();

    // read the time increment in seconds
    double timeInterval = clock.getCurrentTimeSeconds();

    // restart the simulation clock
    clock.reset();
    clock.start();

    // signal frequency counter
    freqCounterHaptics.signal(1);

    /////////////////////////////////////////////////////////////////////
    // HAPTIC FORCE COMPUTATION
    /////////////////////////////////////////////////////////////////////

    // compute global reference frames for each object
    world->computeGlobalPositions(true);

    // update position and orientation of tool
    tool->updateFromDevice();

    // compute interaction forces
    updating.lock();
    tool->computeInteractionForces();
    updating.unlock();

    cVector3d springForce;
    {
      const std::lock_guard<std::mutex> lock(patchDragMutex);
      patchDragCursor = tool->getDeviceGlobalPos();
      patchDragHeld = tool->getUserSwitch(1);
      if (!patchDragHeld)
        patchDragForce.zero();
      springForce = patchDragForce;
    }
    const double magnitude = springForce.length();
    if (maxPatchForce > 0.0 && magnitude > 0.0 && std::isfinite(magnitude)) {
      if (magnitude > maxPatchForce)
        springForce *= maxPatchForce / magnitude;
      auto force = tool->getDeviceGlobalForce() + springForce;
      const double total = force.length();
      if (total > maxForce)
        force *= maxForce / total;
      tool->setDeviceGlobalForce(force);
    }

    // send forces to haptic device
    tool->applyToDevice();
  }

  // exit haptics thread
  simulationFinished = true;
}

//------------------------------------------------------------------------------
