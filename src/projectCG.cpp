// City Rescue: Web Guardian - C++17 and WinBGIm.
#include <graphics.h>
#include <windows.h>
#include <mmsystem.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <ctime>
#include <vector>
/*
$env:Path = "C:\msys64\ucrt64\bin;" + $env:Path
& "C:\msys64\ucrt64\bin\g++.exe" projectCG.cpp fix.cpp -o projectCG.exe -std=c++17 -I"C:\Users\Dell\Downloads\WinBGIm-64-1.0.1\WinBGIm-64-1.0.1\WinBGIm-64-1.0.1\libbgi\include\bgi" -L"C:\Users\Dell\Downloads\WinBGIm-64-1.0.1\WinBGIm-64-1.0.1\WinBGIm-64-1.0.1\build\libbgi" -lbgi -lgdi32 -lcomdlg32 -luuid -loleaut32 -lole32 -lwinmm
if ($LASTEXITCODE -eq 0) { .\projectCG.exe }

-afrackerman heh!
*/
 
// Window layout and world-to-screen transforms.
int SCREEN_W = 1500, SCREEN_H = 800; // whole window (auto-sized in main)
int VIEW_W = 912, VIEW_H = 532;      // city viewport (rest = side bar + bottom bar)
int SIDE_W = 288, BOTTOM_H = 68;
bool windowMaximized = false;
HWND gameWindowHandle = NULL;
RECT monitorWorkArea = {0, 0, 0, 0};
RECT savedWindowedRect = {0, 0, 0, 0};
LONG_PTR windowedWindowStyle = 0, windowedExtendedStyle = 0;
bool savedWindowedRectValid = false;
const double X_MIN = 0.0, X_MAX = 120.0, Y_MIN = 0.0, Y_MAX = 70.0;
double SX = 1.0, SY = 1.0, MAP_X = 0.0, MAP_Y = 0.0;
const double GROUND_Y = 5.0;

int toScreenX(double wx) { return (int)floor(MAP_X + SX * (wx - X_MIN) + 0.5); }
int toScreenY(double wy) { return (int)floor(MAP_Y + (Y_MAX - wy) * SY + 0.5); }
double screenToWorldX(int u) { return X_MIN + (u - MAP_X) / SX; }
double screenToWorldY(int v) { return Y_MAX - (v - MAP_Y) / SY; }

void updateWorldTransform()
{
  SX = SY = (VIEW_W - 1) / (X_MAX - X_MIN);
  if ((VIEW_H - 1) / (Y_MAX - Y_MIN) < SX)
    SX = SY = (VIEW_H - 1) / (Y_MAX - Y_MIN);
  MAP_X = (VIEW_W - 1 - (X_MAX - X_MIN) * SX) / 2.0;
  MAP_Y = (VIEW_H - 1 - (Y_MAX - Y_MIN) * SY) / 2.0;
}

#define PANEL_BG COLOR(15, 15, 25)
#define ROUTE_COL COLOR(0, 235, 255)
#define RED_SUIT COLOR(205, 25, 35)
#define BLUE_SUIT COLOR(30, 70, 200)

void configureLayout(int w, int h)
{
  if (w < 640) w = 640;
  if (h < 480) h = 480;
  SCREEN_W = w;
  SCREEN_H = h;
  SIDE_W = (int)(SCREEN_W * 0.23);
  if (SIDE_W < 250) SIDE_W = 250;
  if (SIDE_W > 400) SIDE_W = 400;
  if (SIDE_W >= SCREEN_W / 2)
    SIDE_W = SCREEN_W / 3;
  BOTTOM_H = 72;
  if (BOTTOM_H >= SCREEN_H / 4)
    BOTTOM_H = SCREEN_H / 8;
  VIEW_W = SCREEN_W - SIDE_W;
  VIEW_H = SCREEN_H - BOTTOM_H;
  updateWorldTransform();
}

void updateLayout()
{
  RECT client;
  if (gameWindowHandle != NULL && GetClientRect(gameWindowHandle, &client))
    configureLayout(client.right - client.left, client.bottom - client.top);
  else
    configureLayout(getmaxx() + 1, getmaxy() + 1);
}

// ---------- physics / search constants ----------
const double G = 9.81;
const double PI = 3.14159265358979323846;
const double DEG2RAD = PI / 180.0, RAD2DEG = 180.0 / PI;
const double DT = 1.0 / 120.0; // animation step
const double SEARCH_DT = DT;   // MUST equal DT (the replay plays one recorded point per DT)
const double BODY_R = 0.8;
const double LMIN = 8.0, LMAX = 40.0;
const double GOAL_HALF_MAX = 3.0; // Half-width (m) of the landing strip.
const int MAX_SWINGS = 4; // includes the initial tower swing
const double SWING_MAX_T = 6.0, FLIGHT_MAX_T = 6.0;
const long MAX_NODES = 60000; // Search effort limit.
const double MAX_SEARCH_SEC = 4.0;

int swingHalfCycles = 0;
bool autoReleaseAssist = false;

// Release angles are sampled every 5 degrees.
const int NUM_ANGLES = 29;
const double RELEASE_ANGLES[NUM_ANGLES] = {
    -70, -65, -60, -55, -50, -45, -40, -35, -30, -25, -20, -15, -10, -5, 0,
    5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70};
const int NUM_ATTACH = 3;
const double ATTACH_DIST[NUM_ATTACH] = {16, 28, LMAX};

// ---------- data structures (world coordinates, metres) ----------
struct Building
{
  double x, y, w, h;
}; // (x,y) = bottom-left
struct Anchor
{
  double x, y;
};
struct Point2
{
  double x, y;
  Point2(double px = 0.0, double py = 0.0) : x(px), y(py) {}
};
struct TracePt // one recorded simulation step: position + attached anchor (-1 = flying)
{
  double x, y;
  int anchor;
  TracePt(double px = 0.0, double py = 0.0, int a = -1) : x(px), y(py), anchor(a) {}
};
struct Body
{
  double x, y, vx, vy;
};
struct Swing
{
  double ax, ay, L, theta, omega;
};
struct RouteStep
{
  int anchor;
  double angleDeg;
  size_t attachTick;
  size_t releaseTick;
};

double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

const int NUM_BUILDINGS = 6, NUM_ANCHORS = 5;
Building buildings[NUM_BUILDINGS];
Anchor anchors[NUM_ANCHORS] = {{12, 64}, {26, 60}, {52, 60}, {78, 60}, {100, 60}};
Point2 startPoint(8, 56);
Point2 goalPoint(108, 25);
int goalBuilding = 5;
double goalHalf = GOAL_HALF_MAX;
const int RESCUE_BUILDING = 4;
const int EXTRACTION_BUILDING = 5;
Point2 civilianPoint;
Point2 extractionPoint;

// The goal is a landing strip centred at goalPoint.x on the selected roof.
void setGoalOnBuilding(int bi, double wx)
{
  const Building &b = buildings[bi];
  goalHalf = GOAL_HALF_MAX < b.w / 2 ? GOAL_HALF_MAX : b.w / 2;
  goalPoint.x = clampd(wx, b.x + goalHalf, b.x + b.w - goalHalf);
  goalPoint.y = b.y + b.h;
  goalBuilding = bi;
}

void loadCity()
{
  Building base[NUM_BUILDINGS] = {
      {0, GROUND_Y, 6, 47},
      {14, GROUND_Y, 10, 18}, {34, GROUND_Y, 8, 22}, {54, GROUND_Y, 10, 18}, {76, GROUND_Y, 9, 24}, {98, GROUND_Y, 18, 20}};
  for (int i = 0; i < NUM_BUILDINGS; i++)
    buildings[i] = base[i];
  civilianPoint = Point2(buildings[RESCUE_BUILDING].x + buildings[RESCUE_BUILDING].w / 2.0,
                         buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + 0.9);
  extractionPoint = Point2(buildings[EXTRACTION_BUILDING].x + buildings[EXTRACTION_BUILDING].w / 2.0,
                           buildings[EXTRACTION_BUILDING].y + buildings[EXTRACTION_BUILDING].h);
  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
}

// ===== STAGE 6: collision detection =====
bool circleHitsRect(double cx, double cy, double r, const Building &b)
{
  double nx = clampd(cx, b.x, b.x + b.w), ny = clampd(cy, b.y, b.y + b.h);
  double dx = cx - nx, dy = cy - ny;
  return dx * dx + dy * dy < r * r;
}

// Liang-Barsky / slab test: does segment (x0,y0)-(x1,y1) intersect the rectangle?
bool segmentHitsRect(double x0, double y0, double x1, double y1, const Building &b)
{
  double t0 = 0.0, t1 = 1.0, dx = x1 - x0, dy = y1 - y0;
  double p[4] = {-dx, dx, -dy, dy};
  double q[4] = {x0 - b.x, (b.x + b.w) - x0, y0 - b.y, (b.y + b.h) - y0};
  for (int i = 0; i < 4; i++)
  {
    if (fabs(p[i]) < 1e-12)
    {
      if (q[i] < 0)
        return false;
    }
    else
    {
      double t = q[i] / p[i];
      if (p[i] < 0)
      {
        if (t > t1)
          return false;
        if (t > t0)
          t0 = t;
      }
      else
      {
        if (t < t0)
          return false;
        if (t < t1)
          t1 = t;
      }
    }
  }
  return true;
}

bool ropeClear(int ai, const Body &b)
{
  for (int i = 0; i < NUM_BUILDINGS; i++)
    if (segmentHitsRect(anchors[ai].x, anchors[ai].y, b.x, b.y, buildings[i]))
      return false;
  return true;
}

bool outOfWorld(const Body &b)
{
  return b.x < X_MIN + BODY_R || b.x > X_MAX - BODY_R || b.y > Y_MAX - BODY_R;
}

// While swinging, ANY contact (body, rope, ground, edge) is a crash
bool swingCrash(const Body &b, int ai)
{
  if (outOfWorld(b) || b.y - BODY_R <= GROUND_Y)
    return true;
  for (int i = 0; i < NUM_BUILDINGS; i++)
    if (circleHitsRect(b.x, b.y, BODY_R, buildings[i]) ||
        segmentHitsRect(anchors[ai].x, anchors[ai].y, b.x, b.y, buildings[i]))
      return true;
  return false;
}

enum Contact
{
  C_NONE,
  C_LAND,
  C_CRASH
};
int landedOn = -2; // Roof index of last landing (-1 = ground, -2 = none).
char lastFlightFailure[32] = "BUILDING COLLISION";

// In flight: touching a roof/ground from above = landing, anything else = crash
Contact flightContact(Body &b)
{
  landedOn = -2;
  if (outOfWorld(b))
  {
    strcpy(lastFlightFailure, "WORLD BOUNDARY");
    return C_CRASH;
  }
  for (int i = 0; i < NUM_BUILDINGS; i++)
  {
    const Building &bd = buildings[i];
    if (circleHitsRect(b.x, b.y, BODY_R, bd))
    {
      double top = bd.y + bd.h;
      if (b.y >= top && b.vy <= 0)
      {
        double dx = b.x - clampd(b.x, bd.x, bd.x + bd.w);
        double h2 = BODY_R * BODY_R - dx * dx;
        b.y = top + sqrt(h2 > 0 ? h2 : 0);
        b.vx = b.vy = 0;
        landedOn = i;
        return C_LAND;
      }
      strcpy(lastFlightFailure, "BUILDING COLLISION");
      return C_CRASH;
    }
  }
  if (b.y - BODY_R <= GROUND_Y)
  {
    b.y = GROUND_Y + BODY_R;
    b.vx = b.vy = 0;
    landedOn = -1;
    return C_LAND;
  }
  return C_NONE;
}

// Success requires landing on the active goal roof and inside its landing strip.
bool atGoal(const Body &b)
{
  return landedOn == goalBuilding && fabs(b.x - goalPoint.x) <= goalHalf;
}

// ===== STAGE 4: pendulum (semi-implicit Euler) =====
void swingStep(Swing &s, double dt)
{
  s.omega -= (G / s.L) * sin(s.theta) * dt; // Eq.7
  s.theta += s.omega * dt;                  // Eq.8 (uses the NEW omega)
}
void swingPos(const Swing &s, Body &b) // Eq.5, Eq.6
{
  b.x = s.ax + s.L * sin(s.theta);
  b.y = s.ay - s.L * cos(s.theta);
  b.vx = s.L * s.omega * cos(s.theta);
  b.vy = s.L * s.omega * sin(s.theta);
}
// attach the web: rope length = current distance, keep only the tangential speed
bool makeSwing(int ai, const Body &b, Swing &s)
{
  double dx = b.x - anchors[ai].x, dy = anchors[ai].y - b.y;
  double L = sqrt(dx * dx + dy * dy);
  if (L < LMIN || L > LMAX)
    return false;
  if (dy < 0.1 * L)
    return false; // body must hang below the anchor (rope taut)
  s.ax = anchors[ai].x;
  s.ay = anchors[ai].y;
  s.L = L;
  s.theta = atan2(dx, dy);
  s.omega = (b.vx * cos(s.theta) + b.vy * sin(s.theta)) / L;
  return true;
}
double swingEnergy(const Swing &s) { return 0.5 * s.L * s.L * s.omega * s.omega - G * s.L * cos(s.theta); } // Eq.9

// ===== STAGE 5: projectile =====
void flightStep(Body &b, double dt)
{
  b.x += b.vx * dt;
  b.y += b.vy * dt - 0.5 * G * dt * dt;
  b.vy -= G * dt;
}
double predictLandingX(const Body &b, double yL) // Eq.12
{
  double disc = b.vy * b.vy + 2 * G * (b.y - yL);
  if (disc < 0)
    return b.x;
  return b.x + b.vx * (b.vy + sqrt(disc)) / G;
}

// ===== STAGE 7: route search (depth-first, <=4 swings, branch pruning) =====
double bestTime = 1e18;
bool hasBest = false;
int bestCount = 0;
long nodes = 0;
bool searchAborted = false; // Search effort limit reached.
clock_t searchStart = 0;
RouteStep curSteps[MAX_SWINGS], bestSteps[MAX_SWINGS];
std::vector<TracePt> trace, bestTrace; // bestTrace = FULL route: origin, every swing, every flight, landing
char routeText[128] = "";

void searchFlight(Body b, double t0, int depth, int fromAnchor);
void applyMissionLaunchImpulse(const Body &start, Swing &swing, bool allowRescueTakeoff);

bool crossedSwingBottom(double previous, double current)
{
  return (previous < 0.0 && current >= 0.0) ||
         (previous > 0.0 && current <= 0.0);
}

void advanceHalfCycleCount(int &completed, double previous, double current)
{
  if (crossedSwingBottom(previous, current))
    completed++;
}

bool releaseAngleCrossed(double previous, double current, double angleDeg)
{
  double angle = angleDeg * DEG2RAD;
  return (previous < angle && current >= angle) ||
         (previous > angle && current <= angle);
}

bool releaseRuleAllows(double previous, double current, double vx, double angleDeg, int halfCycles)
{
  return releaseAngleCrossed(previous, current, angleDeg) && vx > 0.0 && halfCycles >= 1;
}

void searchSwingState(int ai, const Body &start, const Swing &initialSwing, double t0, int depth, int initialHalfCycles)
{
  if (searchAborted || t0 >= bestTime)
    return;
  if (!ropeClear(ai, start))
    return;
  curSteps[depth].anchor = ai;
  curSteps[depth].attachTick = (size_t)llround(t0 / SEARCH_DT);
  Swing s = initialSwing;
  size_t mark = trace.size();
  double t = t0, prevTheta = s.theta;
  int halfCycles = initialHalfCycles;
  Body b = start;
  while (t - t0 < SWING_MAX_T && t < bestTime && !searchAborted)
  {
    swingStep(s, SEARCH_DT);
    t += SEARCH_DT;
    swingPos(s, b);
    if (swingCrash(b, ai))
      break; // reject candidate
    trace.push_back(TracePt(b.x, b.y, ai));
    advanceHalfCycleCount(halfCycles, prevTheta, s.theta);
    if (!autoReleaseAssist || (b.vx > 0 && halfCycles >= 1))
    {
      for (int k = 0; k < NUM_ANGLES; k++)
      {
        bool releasePossible = autoReleaseAssist
                                   ? releaseRuleAllows(prevTheta, s.theta, b.vx, RELEASE_ANGLES[k], halfCycles)
                                   : releaseAngleCrossed(prevTheta, s.theta, RELEASE_ANGLES[k]);
        if (releasePossible)
        {
          curSteps[depth].anchor = ai;
          curSteps[depth].angleDeg = RELEASE_ANGLES[k];
          curSteps[depth].releaseTick = (size_t)llround(t / SEARCH_DT);
          size_t m2 = trace.size();
          searchFlight(b, t, depth + 1, ai);
          trace.resize(m2);
        }
      }
    }
    prevTheta = s.theta;
  }
  trace.resize(mark);
}

void searchSwing(int ai, const Body &start, double t0, int depth, bool allowRescueTakeoff = false)
{
  Swing s;
  if (makeSwing(ai, start, s))
  {
    applyMissionLaunchImpulse(start, s, allowRescueTakeoff);
    searchSwingState(ai, start, s, t0, depth, 0);
  }
}

void searchFlight(Body b, double t0, int depth, int fromAnchor)
{
  if (searchAborted || t0 >= bestTime)
    return;
  nodes++;
  if (nodes > MAX_NODES ||
      ((nodes & 15) == 0 && (double)(clock() - searchStart) / CLOCKS_PER_SEC > MAX_SEARCH_SEC))
  {
    searchAborted = true;
    return;
  }
  // pruning: even at the maximum possible speed (energy bound) the goal strip cannot be reached sooner
  double hDrop = b.y - (GROUND_Y + BODY_R);
  if (hDrop < 0)
    hDrop = 0;
  double vmax = sqrt(b.vx * b.vx + b.vy * b.vy + 2.0 * G * hDrop);
  double dxg = fabs(goalPoint.x - b.x) - goalHalf;
  if (dxg < 0)
    dxg = 0;
  if (vmax > 1e-9 && t0 + dxg / vmax >= bestTime)
    return;

  bool done[NUM_ANCHORS][NUM_ATTACH] = {};
  size_t mark = trace.size();
  double t = t0;
  while (t - t0 < FLIGHT_MAX_T && t < bestTime && !searchAborted)
  {
    if (depth < MAX_SWINGS)
    { // try attaching to every other anchor
      for (int j = 0; j < NUM_ANCHORS; j++)
      {
        if (j == fromAnchor)
          continue;
        double dx = b.x - anchors[j].x, dy = b.y - anchors[j].y, d2 = dx * dx + dy * dy;
        bool fire = false;
        for (int m = 0; m < NUM_ATTACH; m++)
          if (!done[j][m] && d2 <= ATTACH_DIST[m] * ATTACH_DIST[m])
          {
            done[j][m] = true;
            fire = true;
          }
        if (fire)
        {
          size_t m2 = trace.size();
          searchSwing(j, b, t, depth);
          trace.resize(m2);
        }
      }
    }
    flightStep(b, SEARCH_DT);
    t += SEARCH_DT;
    Contact c = flightContact(b);
    trace.push_back(TracePt(b.x, b.y, -1));
    if (c == C_NONE)
      continue;
    if (c == C_LAND && atGoal(b) && t < bestTime)
    { // valid route into the goal strip, faster than best
      bestTime = t;
      bestCount = depth;
      hasBest = true;
      for (int i = 0; i < depth; i++)
        bestSteps[i] = curSteps[i];
      bestTrace = trace;
    }
    break; // landed elsewhere or crashed
  }
  trace.resize(mark);
}

// Searches from a free-flight state, a hanging swing state, or an unattached origin.
bool findBestRoute(const Body &s0, bool inAir, int fromAnchor,
                   const Swing *attachedSwing = NULL, int initialHalfCycles = 0,
                   int initialAnchor = -1, bool rescueTakeoff = false)
{
  bestTime = 1e18;
  hasBest = false;
  bestCount = 0;
  nodes = 0;
  searchAborted = false;
  searchStart = clock();
  trace.clear();
  bestTrace.clear();
  routeText[0] = 0;
  trace.push_back(TracePt(s0.x, s0.y, initialAnchor)); // origin is the first point of the route
  if (inAir)
    searchFlight(s0, 0.0, 0, fromAnchor);
  else if (attachedSwing != NULL && fromAnchor >= 0)
    searchSwingState(fromAnchor, s0, *attachedSwing, 0.0, 0, initialHalfCycles);
  else
    for (int a = 0; a < NUM_ANCHORS; a++)
    {
      size_t m = trace.size();
      searchSwing(a, s0, 0.0, 0, rescueTakeoff);
      trace.resize(m);
    }
  if (hasBest)
  {
    char tmp[32];
    for (int i = 0; i < bestCount; i++)
    {
      sprintf(tmp, "A%d@%d%s", bestSteps[i].anchor + 1, (int)bestSteps[i].angleDeg, i + 1 < bestCount ? " > " : "");
      strcat(routeText, tmp);
    }
  }
  return hasBest;
}

// Simulation state.
enum Mode
{
  M_STAND,
  M_SWING,
  M_FLIGHT,
  M_CRASHED,
  M_REPLAY
};
enum MissionStage
{
  MISSION_INTRO,
  STAGE_1_REACH_CIVILIAN,
  STAGE_2_DELIVER_TO_SAFETY,
  MISSION_COMPLETE,
  MISSION_FAILED
};
enum VisualMode
{
  DAY_MODE,
  NIGHT_MODE
};
Mode mode = M_STAND;
MissionStage missionStage = MISSION_INTRO;
VisualMode visualMode = DAY_MODE;
bool civilianCarried = false;
bool rescueTakeoffPending = false;
Body body;
Swing swing;
int selAnchor = 0, attachedAnchor = -1;
double releaseAngleDeg = 5.0, elapsed = 0.0, predLandX = 0.0;
bool hasPred = false;
const double MISSION_DURATION = 60.0;
const double RESCUE_INTERACTION_DISTANCE = 3.5;
double missionTimeRemaining = MISSION_DURATION;
char failureReason[64] = "";
char status[64], collisionMsg[32], searchMsg[96], hint[160], runRoute[128];
int swingsUsed = 0;
std::vector<Point2> trail, predPath;
int trailCounter = 0;
bool keyDown[256], keyPressed[256];

bool paused = false, slowmo = false, showPaths = true;
double animT = 0.0; // real-time clock for decorations
size_t replayStepIndex = 0, replayTick = 0;
Mode plannedStartMode = M_STAND;
Body plannedStartBody = {0, 0, 0, 0};
int plannedStartAnchor = -1;
int plannedGoalBuilding = -1;
double plannedGoalX = 0.0;
bool plannedWithCivilian = false, plannedWithTakeoff = false;

// Visual effects do not affect physics, collision, or route search.
double fxT = 0.0; // web attach / release burst timer
int fxKind = 0;   // 0 attach, 1 release
Point2 fxPos;
const double CRASH_BURST_SECONDS = 2.2; // length of the comic crash burst
const double FAILURE_SCREEN_DELAY = 1.0; // the burst plays alone this long before the failure menu
double crashT = 0.0; // comic crash burst timer
Point2 crashPos;
int crashPhrase = 0;
double celebT = -1.0; // goal celebration clock (-1 = off)
Point2 celebPos;
bool emergencyPlayed = false;
double introT = 0.0;
bool soundEnabled = true, ambienceEnabled = true, ambienceOpen = false;
bool failureAudioPending = false, successAudioPending = false;
bool swingAudioPlayed = false;
int successAudioStep = 0;
char audioStatus[64] = "Audio: ready";


struct GameRecords
{
  int totalRescues; 
  double bestTime;  
};
GameRecords records = {0, -1.0};
const int MAX_RECORDED_RESCUES = 99999999;
const char *const RECORDS_FILE_NAME = "city_rescue_records.txt";
char recordsPath[MAX_PATH + 32] = ""; // empty = persistence off (the self-test default)
char recordsStatus[64] = "Records: not loaded";
bool recordsFileUnreadable = false; // an existing file failed validation; it is kept as .bad on save
bool recordsSaveOk = true;
double lastCompletionTime = -1.0, lastPreviousBest = -1.0; // shown on the MISSION COMPLETE screen
bool lastCompletionNewBest = false;
bool replayCompletionNoRecord = false;
int missionIdentity = 1;
int recordedMissionIdentity = 0;
bool missionCompletionRecorded = false;
bool currentRunIsReplay = false;
const char *const RESCUE_AMBIENCE_PATH = "assets\\audio\\rescue_ambience.wav";

struct GameWindowSearch
{
  DWORD processId;
  HWND window;
};

BOOL CALLBACK findGameWindowCallback(HWND window, LPARAM parameter)
{
  GameWindowSearch *search = (GameWindowSearch *)parameter;
  DWORD processId = 0;
  GetWindowThreadProcessId(window, &processId);
  if (processId == search->processId)
  {
    char title[128] = "";
    GetWindowTextA(window, title, sizeof(title));
    if (strcmp(title, "CITY RESCUE: WEB GUARDIAN") == 0)
    {
      search->window = window;
      return FALSE;
    }
  }
  return TRUE;
}

HWND findCurrentGameWindow()
{
  GameWindowSearch search = {GetCurrentProcessId(), NULL};
  EnumWindows(findGameWindowCallback, (LPARAM)&search);
  return search.window;
}

void toggleWindowMaximize()
{
  if (gameWindowHandle == NULL)
    gameWindowHandle = findCurrentGameWindow();
  if (gameWindowHandle == NULL)
  {
    strcpy(status, "Window handle unavailable");
    return;
  }

  if (!windowMaximized)
  {
    if (!GetWindowRect(gameWindowHandle, &savedWindowedRect))
    {
      strcpy(status, "Could not save windowed position");
      return;
    }
    savedWindowedRectValid = true;
    SetLastError(0);
    LONG_PTR previousStyle =
        SetWindowLongPtr(gameWindowHandle, GWL_STYLE, WS_POPUP | WS_VISIBLE);
    if (previousStyle == 0 && GetLastError() != 0)
    {
      strcpy(status, "Could not switch to fullscreen style");
      return;
    }
    if (!SetWindowPos(gameWindowHandle, NULL, monitorWorkArea.left, monitorWorkArea.top,
                      monitorWorkArea.right - monitorWorkArea.left,
                      monitorWorkArea.bottom - monitorWorkArea.top,
                      SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED | SWP_SHOWWINDOW))
    {
      SetWindowLongPtr(gameWindowHandle, GWL_STYLE, windowedWindowStyle);
      SetWindowPos(gameWindowHandle, NULL,
                   savedWindowedRect.left, savedWindowedRect.top,
                   savedWindowedRect.right - savedWindowedRect.left,
                   savedWindowedRect.bottom - savedWindowedRect.top,
                   SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED | SWP_SHOWWINDOW);
      strcpy(status, "Could not fill the display work area");
      return;
    }
    windowMaximized = true;
  }
  else
  {
    if (!savedWindowedRectValid)
    {
      strcpy(status, "Windowed position unavailable");
      return;
    }
    SetLastError(0);
    LONG_PTR previousStyle =
        SetWindowLongPtr(gameWindowHandle, GWL_STYLE, windowedWindowStyle);
    if (previousStyle == 0 && GetLastError() != 0)
    {
      strcpy(status, "Could not restore windowed style");
      return;
    }
    if (!SetWindowPos(gameWindowHandle, NULL,
                      savedWindowedRect.left, savedWindowedRect.top,
                      savedWindowedRect.right - savedWindowedRect.left,
                      savedWindowedRect.bottom - savedWindowedRect.top,
                      SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED | SWP_SHOWWINDOW))
    {
      strcpy(status, "Could not restore windowed size");
      return;
    }
    windowMaximized = false;
  }
  SetForegroundWindow(gameWindowHandle);
  updateLayout();
}

const int NUM_PHRASES = 8;
const char *const PHRASES[NUM_PHRASES] = {
    "OOPS!", "THWIP... CRASH!", "WEB-SLIP!", "NOT AGAIN!", "SPIDEY DOWN!", "BOOM!", "SMASH!", "POW!"};

bool missionIsActive()
{
  return missionStage == STAGE_1_REACH_CIVILIAN ||
         missionStage == STAGE_2_DELIVER_TO_SAFETY;
}

bool civilianIsCarried()
{
  return civilianCarried;
}

void applyMissionLaunchImpulse(const Body &start, Swing &attachedSwing, bool allowRescueTakeoff)
{
  if (!allowRescueTakeoff || !rescueTakeoffPending || !civilianCarried ||
      missionStage != STAGE_2_DELIVER_TO_SAFETY || fabs(attachedSwing.omega) > 1e-9)
    return;

  double direction = attachedSwing.theta < 0.0 ? -1.0 : 1.0;
  if (fabs(attachedSwing.theta) < 1e-6)
    direction = start.x >= attachedSwing.ax ? 1.0 : -1.0;
  attachedSwing.omega = direction * 0.25;
}

bool resolveProjectFile(const char *relativePath, char *resolved, size_t capacity)
{
  char executable[MAX_PATH];
  DWORD length = GetModuleFileNameA(NULL, executable, MAX_PATH);
  if (length > 0 && length < MAX_PATH)
  {
    char *separator = strrchr(executable, '\\');
    if (separator != NULL)
    {
      separator[1] = 0;
      int written = snprintf(resolved, capacity, "%s%s", executable, relativePath);
      if (written > 0 && (size_t)written < capacity &&
          GetFileAttributesA(resolved) != INVALID_FILE_ATTRIBUTES)
        return true;
    }
  }

  char workingDirectory[MAX_PATH];
  DWORD workingLength = GetCurrentDirectoryA(MAX_PATH, workingDirectory);
  if (workingLength > 0 && workingLength < MAX_PATH)
  {
    int written = snprintf(resolved, capacity, "%s\\%s", workingDirectory, relativePath);
    if (written > 0 && (size_t)written < capacity &&
        GetFileAttributesA(resolved) != INVALID_FILE_ATTRIBUTES)
      return true;
  }
  return false;
}

// Counts one completed mission. A best time is replaced only by a strictly lower,
// valid time. Returns true when the time is a new personal best (including the first).
bool applyCompletionToRecords(GameRecords &r, double completionTime)
{
  if (!(completionTime > 0.0) || !std::isfinite(completionTime))
    return false; // not a real completion time: change nothing
  if (r.totalRescues < MAX_RECORDED_RESCUES)
    r.totalRescues++;
  if (r.bestTime < 0.0 || completionTime < r.bestTime)
  {
    r.bestTime = completionTime;
    return true;
  }
  return false;
}

// A record set is consistent only if "no completions" and "no best time" go together.
bool recordsAreValid(int total, double best)
{
  if (total < 0 || total > MAX_RECORDED_RESCUES)
    return false;
  if (total == 0)
    return best < 0.0;
  return best > 0.0 && best < 1e6 && std::isfinite(best);
}

// Records live beside the executable (falls back to the working directory).
// A path that would not fit is never truncated: persistence is switched off instead.
void initRecordsPath()
{
  recordsPath[0] = 0;
  char executable[MAX_PATH];
  DWORD length = GetModuleFileNameA(NULL, executable, MAX_PATH);
  char *separator = length > 0 && length < MAX_PATH ? strrchr(executable, '\\') : NULL;
  if (separator != NULL)
    separator[1] = 0;
  else
  {
    DWORD workingLength = GetCurrentDirectoryA(MAX_PATH - 1, executable);
    if (workingLength == 0 || workingLength >= MAX_PATH - 1)
      executable[0] = 0;
    else
      strcat(executable, "\\");
  }
  if (strlen(executable) + strlen(RECORDS_FILE_NAME) >= MAX_PATH)
  {
    strcpy(recordsStatus, "Records disabled: folder path too long");
    return;
  }
  strcpy(recordsPath, executable);
  strcat(recordsPath, RECORDS_FILE_NAME);
}

// Missing file = first launch (no records). A damaged file is never trusted.
bool loadRecords()
{
  records.totalRescues = 0;
  records.bestTime = -1.0;
  recordsFileUnreadable = false;
  if (!recordsPath[0])
    return false;
  FILE *file = fopen(recordsPath, "r");
  if (file == NULL)
  {
    strcpy(recordsStatus, "No records yet");
    return true;
  }
  char line[128];
  bool header = false, haveTotal = false, haveBest = false, malformed = false;
  int total = 0;
  double best = -1.0;
  while (fgets(line, sizeof(line), file) != NULL)
  {
    int version = 0;
    if (!header)
    {
      if (sscanf(line, "CITY_RESCUE_RECORDS %d", &version) == 1 && version == 1)
        header = true;
      else
      {
        malformed = true;
        break;
      }
    }
    else if (sscanf(line, "total_rescues %d", &total) == 1)
      haveTotal = true;
    else if (sscanf(line, "best_time %lf", &best) == 1)
      haveBest = true;
  }
  fclose(file);
  if (malformed || !header || !haveTotal || !haveBest || !recordsAreValid(total, best))
  {
    recordsFileUnreadable = true;
    strcpy(recordsStatus, "Records file unreadable - starting fresh");
    return false;
  }
  records.totalRescues = total;
  records.bestTime = best < 0.0 ? -1.0 : best;
  strcpy(recordsStatus, "Records loaded");
  return true;
}

// Writes a temporary file, then swaps it in, so an interrupted save never
// leaves a half-written record file. An unreadable old file is kept as .bad.
bool saveRecords()
{
  if (!recordsPath[0])
  {
    recordsSaveOk = true;
    return true; // persistence off
  }
  char tempPath[sizeof(recordsPath) + 8], badPath[sizeof(recordsPath) + 8];
  snprintf(tempPath, sizeof(tempPath), "%s.tmp", recordsPath);
  snprintf(badPath, sizeof(badPath), "%s.bad", recordsPath);
  if (recordsFileUnreadable)
  {
    MoveFileExA(recordsPath, badPath, MOVEFILE_REPLACE_EXISTING);
    recordsFileUnreadable = false;
  }
  FILE *file = fopen(tempPath, "w");
  bool ok = file != NULL;
  if (ok)
  {
    ok = fprintf(file, "CITY_RESCUE_RECORDS 1\ntotal_rescues %d\nbest_time %.6f\n",
                 records.totalRescues, records.bestTime < 0.0 ? -1.0 : records.bestTime) > 0;
    ok = fclose(file) == 0 && ok;
  }
  if (ok)
    ok = MoveFileExA(tempPath, recordsPath, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
  if (!ok)
  {
    DeleteFileA(tempPath);
    strcpy(recordsStatus, "Could not save records");
    recordsSaveOk = false;
    return false;
  }
  strcpy(recordsStatus, "Records saved");
  recordsSaveOk = true;
  return true;
}

void playEffect(const char *path)
{
  if (!soundEnabled)
    return;
  char resolved[MAX_PATH];
  if (!resolveProjectFile(path, resolved, sizeof(resolved)))
  {
    sprintf(audioStatus, "Missing audio: %.42s", path);
    return;
  }
  if (!PlaySoundA(resolved, NULL, SND_FILENAME | SND_ASYNC | SND_NODEFAULT))
    strcpy(audioStatus, "SFX playback failed");
  else
    strcpy(audioStatus, "SFX playback started");
}

void startAmbience()
{
  if (!ambienceEnabled || ambienceOpen)
    return;
  char path[MAX_PATH];
  if (!resolveProjectFile(RESCUE_AMBIENCE_PATH, path, sizeof(path)))
  {
    strcpy(audioStatus, "Missing audio: rescue ambience");
    return;
  }
  char command[MAX_PATH + 80], error[128];
  sprintf(command, "open \"%s\" type waveaudio alias cityambience", path);
  MCIERROR result = mciSendStringA(command, NULL, 0, NULL);
  if (result == 0)
  {
    result = mciSendStringA("play cityambience repeat", NULL, 0, NULL);
    if (result == 0)
      ambienceOpen = true;
    else
      mciSendStringA("close cityambience", NULL, 0, NULL);
  }
  if (result != 0)
  {
    mciGetErrorStringA(result, error, sizeof(error));
    sprintf(audioStatus, "Ambience unavailable: %.35s", error);
  }
  else
    strcpy(audioStatus, "Audio: city ambience on");
}

void stopAmbience()
{
  if (ambienceOpen)
  {
    mciSendStringA("stop cityambience", NULL, 0, NULL);
    mciSendStringA("close cityambience", NULL, 0, NULL);
    ambienceOpen = false;
  }
}

void startFx(int kind, double x, double y)
{
  fxT = 0.35;
  fxKind = kind;
  fxPos = Point2(x, y);
}

void startCrash(double x, double y)
{
  crashT = CRASH_BURST_SECONDS;
  crashPos = Point2(x, y);
  crashPhrase = rand() % NUM_PHRASES;
  failureAudioPending = true;
  playEffect("crash.wav");
}

void completeMission()
{
  double safeRoofY = buildings[EXTRACTION_BUILDING].y + buildings[EXTRACTION_BUILDING].h;
  if (!civilianCarried || missionStage != STAGE_2_DELIVER_TO_SAFETY ||
      landedOn != EXTRACTION_BUILDING || !atGoal(body) ||
      body.y < safeRoofY || body.y > safeRoofY + BODY_R + 1e-6)
    return;
  if (missionStage == MISSION_COMPLETE)
    return;
  missionStage = MISSION_COMPLETE;
  lastCompletionTime = elapsed;
  lastPreviousBest = records.bestTime;
  bool missionAlreadyRecorded = missionCompletionRecorded ||
                                recordedMissionIdentity == missionIdentity;
  replayCompletionNoRecord = currentRunIsReplay || missionAlreadyRecorded;
  if (!missionAlreadyRecorded && !currentRunIsReplay)
  {
    lastCompletionNewBest = applyCompletionToRecords(records, elapsed);
    missionCompletionRecorded = true;
    recordedMissionIdentity = missionIdentity;
    saveRecords();
  }
  else
  {
    lastCompletionNewBest = false;
  }
  mode = M_STAND;
  attachedAnchor = -1;
  celebT = 0.0;
  celebPos = Point2(body.x, body.y);
  successAudioPending = true;
  successAudioStep = 0;
  playEffect("assets\\audio\\landing.wav");
  strcpy(status, "MISSION COMPLETE!");
}

void failMission(const char *reason)
{
  if (mode == M_CRASHED)
    return;
  mode = M_CRASHED;
  missionStage = MISSION_FAILED;
  celebT = -1.0;
  successAudioPending = false;
  strncpy(failureReason, reason, sizeof(failureReason) - 1);
  failureReason[sizeof(failureReason) - 1] = 0;
  startCrash(body.x, body.y);
  strcpy(collisionMsg, reason);
  sprintf(status, "FAILED: %.34s", reason);
}

// reset the character, timer and HUD (the planned route is kept so X can replay it again)
void resetState()
{
  body.x = startPoint.x;
  body.y = startPoint.y;
  body.vx = body.vy = 0;
  mode = M_SWING;
  attachedAnchor = 0;
  selAnchor = 0;
  releaseAngleDeg = 5.0;
  swingHalfCycles = 0;
  if (!makeSwing(attachedAnchor, body, swing))
  {
    mode = M_STAND;
    attachedAnchor = -1;
  }
  elapsed = 0;
  hasPred = false;
  trail.clear();
  predPath.clear();
  trailCounter = 0;
  replayStepIndex = 0;
  replayTick = 0;
  fxT = 0;
  crashT = 0;
  celebT = -1.0;
  crashPhrase = 0;
  failureAudioPending = false;
  successAudioPending = false;
  successAudioStep = 0;
  swingAudioPlayed = false;
  swingsUsed = 0;
  runRoute[0] = 0;
  landedOn = -2;
  failureReason[0] = 0;
  paused = false;
  slowmo = false;
  PlaySoundA(NULL, NULL, 0);
  strcpy(status, mode == M_SWING ? "Hanging from tower - SPACE to release" : "Start anchor unavailable");
  strcpy(collisionMsg, "NONE");
}

void clearSearch()
{
  bestTrace.clear();
  hasBest = false;
  bestTime = 1e18;
  bestCount = 0;
  nodes = 0;
  searchAborted = false;
  routeText[0] = 0;
  plannedGoalBuilding = -1;
  plannedGoalX = 0.0;
  plannedWithCivilian = false;
  plannedWithTakeoff = false;
  plannedStartMode = M_STAND;
  plannedStartBody = Body{0, 0, 0, 0};
  plannedStartAnchor = -1;
  replayStepIndex = 0;
  replayTick = 0;
  strcpy(searchMsg, "Search: press ENTER");
}

void beginMission()
{
  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  rescueTakeoffPending = false;
  missionTimeRemaining = MISSION_DURATION;
  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
  strcpy(status, "Rescue the civilian - reach the marked rooftop");
  startAmbience();
}

void resetMission()
{
  stopAmbience();
  resetState();
  clearSearch();
  missionStage = MISSION_INTRO;
  civilianCarried = false;
  rescueTakeoffPending = false;
  missionTimeRemaining = MISSION_DURATION;
  introT = 0.0;
  emergencyPlayed = false;
  replayCompletionNoRecord = false;
  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
  strcpy(status, "Emergency incoming");
}

void startReplay()
{
  if (!hasBest || bestTrace.size() < 2)
  {
    strcpy(status, "No route: press ENTER first");
    return;
  }
  bool extractionStage = missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried;
  if ((missionStage != STAGE_1_REACH_CIVILIAN && !extractionStage) ||
      plannedGoalBuilding != goalBuilding ||
      fabs(plannedGoalX - goalPoint.x) > 1e-9 ||
      plannedWithCivilian != civilianCarried ||
      plannedWithTakeoff != rescueTakeoffPending)
  {
    strcpy(status, "Route is not for the current mission objective");
    return;
  }
  if (plannedStartMode != mode || plannedStartAnchor != attachedAnchor ||
      fabs(body.x - plannedStartBody.x) > 1e-6 ||
      fabs(body.y - plannedStartBody.y) > 1e-6 ||
      fabs(body.vx - plannedStartBody.vx) > 1e-6 ||
      fabs(body.vy - plannedStartBody.vy) > 1e-6)
  {
    strcpy(status, "Position changed - press ENTER to replan");
    return;
  }
  paused = false;
  trail.clear();
  predPath.clear();
  trailCounter = 0;
  hasPred = false;
  fxT = 0.0;
  mode = M_REPLAY;
  currentRunIsReplay = true;
  attachedAnchor = bestTrace[0].anchor;
  replayStepIndex = 0;
  replayTick = 0;
  strcpy(status, "REPLAY of planned route");
}

void stopReplay()
{
  if (mode != M_REPLAY)
    return;
  bool stoppedBeforeLaunch = plannedStartMode == M_STAND &&
                             replayTick == 0 &&
                             replayStepIndex == 0 &&
                             attachedAnchor < 0;
  bool pendingLaunch = plannedWithTakeoff;
  if (stoppedBeforeLaunch)
  {
    rescueTakeoffPending = pendingLaunch;
    attachedAnchor = -1;
    mode = M_STAND;
  }
  else if (attachedAnchor >= 0 && makeSwing(attachedAnchor, body, swing) &&
           ropeClear(attachedAnchor, body))
  {
    mode = M_SWING;
  }
  else
  {
    attachedAnchor = -1;
    mode = M_FLIGHT;
  }
  paused = false;
  clearSearch();
  strcpy(status, stoppedBeforeLaunch
                     ? "Replay stopped - manual launch is available"
                     : mode == M_SWING
                           ? "Replay stopped - manual swinging resumed; ENTER to replan"
                           : "Replay stopped - manual flight resumed; ENTER to replan");
}

bool needsRescueRoofClearanceForA5();

bool attachWebToAnchor(int attachAnchor, bool allowRescueTakeoff)
{
  Swing nextSwing;
  if (!makeSwing(attachAnchor, body, nextSwing))
  {
    strcpy(status, "Anchor out of range");
    return false;
  }
  applyMissionLaunchImpulse(body, nextSwing, allowRescueTakeoff);
  if (!ropeClear(attachAnchor, body))
  {
    strcpy(status, "Rope blocked by building");
    return false;
  }
  swing = nextSwing;
  swingHalfCycles = 0;
  attachedAnchor = attachAnchor;
  if (rescueTakeoffPending)
    rescueTakeoffPending = false;
  landedOn = -2;
  if (mode != M_REPLAY)
    mode = M_SWING;
  swingsUsed++;
  char tmp[16];
  sprintf(tmp, "%sA%d", runRoute[0] ? " > " : "", attachAnchor + 1);
  if (strlen(runRoute) < 100)
    strcat(runRoute, tmp);
  startFx(0, anchors[attachAnchor].x, anchors[attachAnchor].y);
  playEffect("assets\\audio\\web_attach.wav");
  swingAudioPlayed = false;
  return true;
}

void tryAttach()
{
  const bool stageA5Clearance = needsRescueRoofClearanceForA5();
  const int attachAnchor = stageA5Clearance ? 3 : selAnchor;
  if (!attachWebToAnchor(attachAnchor, rescueTakeoffPending && mode == M_STAND))
    return;
  strcpy(status, stageA5Clearance
                     ? "Roof clearance on A4 - A5 remains selected"
                     : "Swinging");
}

void changeAnchorSelection(int direction)
{
  if (direction < 0)
    selAnchor = (selAnchor + NUM_ANCHORS - 1) % NUM_ANCHORS;
  else if (direction > 0)
    selAnchor = (selAnchor + 1) % NUM_ANCHORS;
  if (mode == M_STAND)
    strcpy(status, "READY - SPACE to attach");
}

void releaseWeb()
{
  if (mode != M_REPLAY)
    mode = M_FLIGHT;
  attachedAnchor = -1;
  predLandX = predictLandingX(body, GROUND_Y + BODY_R);
  hasPred = true;
  // predicted free-flight path from Eq.10-11 (ignores buildings)
  predPath.clear();
  for (double t = 0; t <= 8.0; t += 0.05)
  {
    double y = body.y + body.vy * t - 0.5 * G * t * t;
    predPath.push_back(Point2(body.x + body.vx * t, y));
    if (y <= GROUND_Y + BODY_R)
      break;
  }
  startFx(1, body.x, body.y);
  playEffect("assets\\audio\\web_release.wav");
  strcpy(status, "Web released - flying");
}

void resolveFlightContact(Contact contact)
{
  if (contact == C_CRASH)
  {
    failMission(lastFlightFailure);
  }
  else if (contact == C_LAND)
  {
    if (missionStage == STAGE_1_REACH_CIVILIAN &&
        landedOn == RESCUE_BUILDING &&
        fabs(body.x - civilianPoint.x) <= goalHalf)
    {
      mode = M_STAND;
      playEffect("assets\\audio\\landing.wav");
      strcpy(status, "Civilian located - press E to rescue");
    }
    else if (civilianCarried &&
             missionStage == STAGE_2_DELIVER_TO_SAFETY &&
             landedOn == EXTRACTION_BUILDING && atGoal(body))
      completeMission();
    else
      failMission(landedOn == -1 ? "GROUND IMPACT" : "UNSAFE LANDING");
  }
}

void stepReplayPhysics();

void rescueCivilian()
{
  if (missionStage != STAGE_1_REACH_CIVILIAN || mode != M_STAND ||
      landedOn != RESCUE_BUILDING)
    return;
  double dx = body.x - civilianPoint.x, dy = body.y - civilianPoint.y;
  if (dx * dx + dy * dy > RESCUE_INTERACTION_DISTANCE * RESCUE_INTERACTION_DISTANCE)
  {
    strcpy(status, "Move closer to the civilian");
    return;
  }
  civilianCarried = true;
  rescueTakeoffPending = true;
  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  setGoalOnBuilding(EXTRACTION_BUILDING, extractionPoint.x);
  clearSearch();
  playEffect("assets\\audio\\rescue.wav");
  strcpy(status, "Civilian aboard - reach the green safe zone");
}

void stepPhysics()
{
  if (mode == M_SWING)
  {
    double prev = swing.theta;
    swingStep(swing, DT);
    swingPos(swing, body);
    elapsed += DT;
    if (swingCrash(body, attachedAnchor))
    {
      failMission("CRASH (swing/rope)");
      return;
    }
    // Count every completed half-swing across physics steps.
    bool crossedBottom = crossedSwingBottom(prev, swing.theta);
    advanceHalfCycleCount(swingHalfCycles, prev, swing.theta);
    if (crossedBottom && !swingAudioPlayed)
    {
      playEffect("assets\\audio\\swing.wav");
      swingAudioPlayed = true;
    }

    // The assist is optional; manual SPACE release remains available at any time.
    if (autoReleaseAssist &&
        releaseRuleAllows(prev, swing.theta, body.vx, releaseAngleDeg, swingHalfCycles))
      releaseWeb();
  }
  else if (mode == M_FLIGHT)
  {
    flightStep(body, DT);
    elapsed += DT;
    Contact c = flightContact(body);
    resolveFlightContact(c);
  }
  else if (mode == M_REPLAY)
    stepReplayPhysics();
  if ((mode == M_SWING || mode == M_FLIGHT || mode == M_REPLAY) && ++trailCounter % 4 == 0)
    trail.push_back(Point2(body.x, body.y));
}

void updateKeys()
{
  for (int i = 0; i < 256; i++)
  {
    bool d = (GetAsyncKeyState(i) & 0x8000) != 0;
    keyPressed[i] = d && !keyDown[i];
    keyDown[i] = d;
  }
}

void invalidateReplay(const char *reason)
{
  bool stoppedBeforeLaunch = plannedStartMode == M_STAND &&
                             replayTick == 0 &&
                             replayStepIndex == 0 &&
                             attachedAnchor < 0;
  bool pendingLaunch = plannedWithTakeoff;
  if (stoppedBeforeLaunch)
  {
    mode = M_STAND;
    attachedAnchor = -1;
    rescueTakeoffPending = pendingLaunch;
  }
  else if (attachedAnchor >= 0 && makeSwing(attachedAnchor, body, swing) &&
           ropeClear(attachedAnchor, body))
  {
    mode = M_SWING;
  }
  else
  {
    attachedAnchor = -1;
    mode = M_FLIGHT;
  }
  paused = false;
  clearSearch();
  strcpy(status, reason);
}

bool replayPositionMatchesPlan()
{
  if (replayTick >= bestTrace.size())
    return false;
  const TracePt &expected = bestTrace[replayTick];
  return fabs(body.x - expected.x) <= 1e-4 &&
         fabs(body.y - expected.y) <= 1e-4;
}

void stepReplayPhysics()
{
  if (replayTick >= bestTrace.size())
  {
    invalidateReplay("Replay ended before reaching the objective");
    return;
  }

  if (attachedAnchor < 0 && replayStepIndex < (size_t)bestCount &&
      replayTick >= bestSteps[replayStepIndex].attachTick)
  {
    int nextAnchor = bestSteps[replayStepIndex].anchor;
    selAnchor = nextAnchor;
    bool launchFromRescueRoof =
        replayStepIndex == 0 && plannedStartMode == M_STAND && plannedWithTakeoff;
    if (!attachWebToAnchor(nextAnchor, launchFromRescueRoof))
    {
      char message[64];
      sprintf(message, "Replay stopped: missed A%d; manual control resumed", nextAnchor + 1);
      invalidateReplay(message);
      return;
    }
  }

  size_t nextTick = replayTick + 1;
  if (attachedAnchor >= 0)
  {
    if (replayStepIndex >= (size_t)bestCount ||
        bestSteps[replayStepIndex].anchor != attachedAnchor)
    {
      invalidateReplay("Replay stopped: unexpected anchor state");
      return;
    }
    const RouteStep &step = bestSteps[replayStepIndex];
    double previousTheta = swing.theta;
    swingStep(swing, DT);
    swingPos(swing, body);
    elapsed += DT;
    if (swingCrash(body, attachedAnchor))
    {
      failMission("CRASH (swing/rope)");
      return;
    }
    bool crossedBottom = crossedSwingBottom(previousTheta, swing.theta);
    advanceHalfCycleCount(swingHalfCycles, previousTheta, swing.theta);
    if (crossedBottom && !swingAudioPlayed)
    {
      playEffect("assets\\audio\\swing.wav");
      swingAudioPlayed = true;
    }
    if (nextTick > step.releaseTick)
    {
      invalidateReplay("Replay stopped: planned release was missed");
      return;
    }
    if (nextTick == step.releaseTick)
    {
      if (!releaseAngleCrossed(previousTheta, swing.theta, step.angleDeg))
      {
        invalidateReplay("Replay stopped: release state diverged from plan");
        return;
      }
      releaseWeb();
      replayStepIndex++;
    }
  }
  else
  {
    flightStep(body, DT);
    elapsed += DT;
    Contact contact = flightContact(body);
    replayTick = nextTick;
    if (contact != C_NONE)
    {
      resolveFlightContact(contact);
      return;
    }
  }

  replayTick = nextTick;
  if (!replayPositionMatchesPlan())
    invalidateReplay("Replay stopped: physics diverged from planned route");
}

// Decoration helpers (visual only).
unsigned hash2(int a, int b)
{
  unsigned h = (unsigned)a * 374761393u + (unsigned)b * 668265263u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}
double wrapX(double x0, double v, double t) // position (m) of an object moving at v m/s, wrapping around the world
{
  double span = X_MAX + 24.0;
  double p = fmod(x0 + v * t, span);
  if (p < 0)
    p += span;
  return p - 12.0;
}
int lighten(int v, int a) { return v + a > 255 ? 255 : v + a; }

// Centre a text box without depending on library text metrics.
void labelBox(int cx, int top, const char *s, int fg, int bg)
{
  int w = 8 * (int)strlen(s);
  int hw = w / 2 + 4;
  if (cx < hw)
    cx = hw;
  if (cx > VIEW_W - hw)
    cx = VIEW_W - hw;
  setfillstyle(SOLID_FILL, bg);
  bar(cx - w / 2 - 3, top, cx + w / 2 + 3, top + 20);
  setcolor(fg);
  rectangle(cx - w / 2 - 3, top, cx + w / 2 + 3, top + 20);
  setbkcolor(bg);
  outtextxy(cx - w / 2, top + 2, (char *)s);
  setbkcolor(BLACK);
}

// Draw a web net with straight spokes and ring segments.
void drawWebNet(int cx, int cy, int R, int spokes, int rings, int col)
{
  setcolor(col);
  for (int s = 0; s < spokes; s++)
  {
    double a = 2.0 * PI * s / spokes;
    line(cx, cy, cx + (int)(R * cos(a)), cy - (int)(R * sin(a)));
  }
  for (int r = 1; r <= rings; r++)
  {
    double rr = (double)R * r / rings;
    for (int s = 0; s < spokes; s++)
    {
      double a1 = 2.0 * PI * s / spokes, a2 = 2.0 * PI * (s + 1) / spokes;
      line(cx + (int)(rr * cos(a1)), cy - (int)(rr * sin(a1)), cx + (int)(rr * cos(a2)), cy - (int)(rr * sin(a2)));
    }
  }
}

// Scene drawing (city viewport).
int nightSkyColor(int screenY, int groundTop)
{
  double t = groundTop > 0 ? clampd((double)screenY / groundTop, 0.0, 1.0) : 0.0;
  return COLOR((int)(8 + 14 * t), (int)(12 + 19 * t), (int)(35 + 42 * t));
}

void drawSky()
{
  int groundTop = toScreenY(GROUND_Y);
  for (int sy = 0; sy < groundTop; sy += 4)
  {
    double t = (double)sy / groundTop;
    int red = visualMode == DAY_MODE ? (int)(40 + 130 * t) : (int)(8 + 14 * t);
    int green = visualMode == DAY_MODE ? (int)(80 + 130 * t) : (int)(12 + 19 * t);
    int blue = visualMode == DAY_MODE ? (int)(160 + 95 * t) : (int)(35 + 42 * t);
    setfillstyle(SOLID_FILL, COLOR(red, green, blue));
    bar(0, sy, VIEW_W, sy + 4);
  }
  if (visualMode == NIGHT_MODE)
  {
    const int moonX = VIEW_W - 112;
    const int moonY = 72;
    int moonGlow = COLOR(13, 22, 47);
    setcolor(moonGlow);
    setfillstyle(SOLID_FILL, moonGlow);
    fillellipse(moonX, moonY, 19, 19);
    int moonColor = COLOR(232, 235, 222);
    setcolor(moonColor);
    setfillstyle(SOLID_FILL, moonColor);
    fillellipse(moonX, moonY, 14, 14);
    int crescentShadow = nightSkyColor(moonY, groundTop);
    setcolor(crescentShadow);
    setfillstyle(SOLID_FILL, crescentShadow);
    fillellipse(moonX + 7, moonY - 5, 12, 12);

    for (int i = 0; i < 58; i++)
    {
      int sx = (int)(hash2(i, 41) % (unsigned)VIEW_W);
      int sy = (int)(hash2(i, 77) % (unsigned)(groundTop > 1 ? groundTop : 1));
      double twinkle = 0.5 + 0.5 * sin(animT * 1.8 + i * 2.13);
      if (twinkle > 0.2)
      {
        int brightness = (int)(135 + 95 * twinkle);
        int starColor = COLOR(brightness - 20, brightness - 8, brightness);
        setcolor(starColor);
        setfillstyle(SOLID_FILL, starColor);
        fillellipse(sx, sy, twinkle > 0.88 ? 2 : 1, twinkle > 0.88 ? 2 : 1);
      }
    }
  }
}

void drawSkyline() // distant low-contrast silhouettes (visual only)
{
  int gt = toScreenY(GROUND_Y);
  setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(92, 122, 178) : COLOR(28, 38, 68));
  for (int k = 0; k < 16; k++)
  {
    unsigned h = hash2(k, 7);
    double wx = k * 8.0 + (h % 5);
    double w = 5.0 + (h >> 4) % 5;
    double ht = 12.0 + (h >> 8) % 26;
    bar(toScreenX(wx), toScreenY(GROUND_Y + ht), toScreenX(wx + w), gt);
  }
}

void drawClouds()
{
  const double cx0[3] = {10, 55, 95}, cy[3] = {64, 44, 66}, sp[3] = {1.2, 0.8, 1.6};
  int cloudColor = visualMode == DAY_MODE ? COLOR(232, 238, 248) : COLOR(70, 78, 105);
  setfillstyle(SOLID_FILL, cloudColor);
  setcolor(cloudColor);
  for (int i = 0; i < 3; i++)
  {
    int x = toScreenX(wrapX(cx0[i], sp[i], animT)), y = toScreenY(cy[i]);
    fillellipse(x, y, 30, 9);
    fillellipse(x - 20, y + 3, 18, 7);
    fillellipse(x + 22, y + 3, 20, 7);
    fillellipse(x + 2, y - 6, 16, 8);
  }
}

void drawBirds()
{
  const int ox[5] = {0, 14, 26, 8, 22}, oy[5] = {0, 6, -3, -10, 12};
  int bx = toScreenX(wrapX(-5, 5.0, animT));
  int by = toScreenY(48 + 3 * sin(animT * 0.6));
  setcolor(visualMode == DAY_MODE ? COLOR(30, 35, 55) : COLOR(130, 145, 180));
  for (int k = 0; k < 5; k++)
  {
    int x = bx + ox[k], y = by + oy[k];
    int w = (int)(4 * sin(animT * 9 + k * 1.7)); // wing flap
    line(x - 6, y - w, x, y);
    line(x, y, x + 6, y - w);
  }
}

void drawGround() // sidewalk + road (the physics ground is the top line, y = GROUND_Y)
{
  int gt = toScreenY(GROUND_Y);
  setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(174, 169, 157) : COLOR(47, 55, 73));
  bar(0, gt, VIEW_W, gt + 15);
  setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(45, 45, 52) : COLOR(23, 28, 40));
  bar(0, gt + 16, VIEW_W, VIEW_H);
  setcolor(visualMode == DAY_MODE ? COLOR(125, 121, 112) : COLOR(75, 84, 105));
  line(0, gt + 14, VIEW_W, gt + 14);
  for (int x = 0; x < VIEW_W; x += 18)
  {
    setcolor(visualMode == DAY_MODE ? COLOR(135, 132, 124) : COLOR(63, 72, 91));
    line(x, gt + 3, x + 9, gt + 3);
    setcolor(visualMode == DAY_MODE ? COLOR(145, 141, 132) : COLOR(70, 79, 98));
    line(x + 4, gt + 8, x + 15, gt + 8);
  }
  setcolor(visualMode == DAY_MODE ? WHITE : COLOR(105, 117, 139));
  line(0, gt, VIEW_W, gt);
  int ly = gt + 42;
  setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(230, 210, 80) : COLOR(145, 128, 73));
  for (int x = 0; x < VIEW_W; x += 52)
    bar(x, ly, x + 27, ly + 2);
  setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(220, 220, 215) : COLOR(112, 121, 139));
  for (int x = 28; x < VIEW_W; x += 86)
    bar(x, VIEW_H - 27, x + 28, VIEW_H - 9);
}

void drawBuildings()
{
  const int tone[NUM_BUILDINGS][3] = {
      {54, 68, 96}, {88, 100, 128}, {100, 112, 138}, {78, 92, 120}, {95, 106, 134}, {86, 98, 126}};
  for (int i = 0; i < NUM_BUILDINGS; i++)
  {
    int l = toScreenX(buildings[i].x), r = toScreenX(buildings[i].x + buildings[i].w);
    int t = toScreenY(buildings[i].y + buildings[i].h), bt = toScreenY(buildings[i].y);
    int cr = tone[i][0], cg = tone[i][1], cb = tone[i][2];
    if (visualMode == NIGHT_MODE)
    {
      cr = 18 + cr / 4;
      cg = 22 + cg / 4;
      cb = 40 + cb / 3;
    }
    if (i == goalBuilding && visualMode == DAY_MODE)
    {
      cr = 60;
      cg = 118;
      cb = 112;
    } // goal building accent
    else if (i == goalBuilding && visualMode == NIGHT_MODE)
    {
      cr = 24;
      cg = 65;
      cb = 72;
    }

    setfillstyle(SOLID_FILL, COLOR(cr, cg, cb)); // front face
    bar(l, t, r, bt);
    setfillstyle(SOLID_FILL, COLOR(cr * 7 / 10, cg * 7 / 10, cb * 7 / 10)); // darker side face
    bar(r - 6, t, r, bt);
    setfillstyle(SOLID_FILL, COLOR(lighten(cr, 45), lighten(cg, 45), lighten(cb, 45))); // roof edge
    bar(l, t, r, t + 3);

    int cols = (r - l - 14) / 13, rows = (bt - t - 40) / 17; // window grid
    int x0 = l + (r - l - 6 - cols * 13) / 2 + 3;
    for (int rr = 0; rr < rows; rr++)
      for (int c = 0; c < cols; c++)
      {
        unsigned windowHash = hash2(i * 29 + c, rr * 7 + i);
        bool lit = windowHash % 100 < (visualMode == NIGHT_MODE ? 44 : 38);
        if (lit)
        {
          if (visualMode == NIGHT_MODE)
            setfillstyle(SOLID_FILL, COLOR(225 + windowHash % 31,
                                           166 + (windowHash >> 5) % 48,
                                           82 + (windowHash >> 10) % 36));
          else
            setfillstyle(SOLID_FILL, COLOR(255, 214, 120));
        }
        else
          setfillstyle(SOLID_FILL, visualMode == DAY_MODE
                                       ? COLOR(cr / 2, cg / 2, cb / 2 + 20)
                                       : COLOR(cr / 2 + 3, cg / 2 + 5, cb / 2 + 10));
        int wx = x0 + c * 13, wy = t + 12 + rr * 17;
        bar(wx, wy, wx + 7, wy + 9);
      }

    int mid = (l + r - 6) / 2; // ground floor: shop windows + door
    setfillstyle(SOLID_FILL, COLOR(150, 190, 220));
    bar(l + 6, bt - 14, mid - 10, bt - 5);
    bar(mid + 10, bt - 14, r - 12, bt - 5);
    setfillstyle(SOLID_FILL, COLOR(40, 42, 55));
    bar(mid - 6, bt - 17, mid + 6, bt);

    setcolor(BLACK);
    rectangle(l, t, r, bt);

    if (i != goalBuilding && i != 0) // rooftop details (visual only) - never on the goal roof
    {
      if (i % 2 == 0)
      {
        setcolor(COLOR(40, 40, 50));
        line(l + 8, t, l + 8, t - 16);
        if (sin(animT * 4.0) > 0)
        {
          setcolor(RED);
          setfillstyle(SOLID_FILL, RED);
          fillellipse(l + 8, t - 18, 2, 2);
        }
      }
      else
      {
        setfillstyle(SOLID_FILL, COLOR(120, 86, 62));
        bar(l + 14, t - 10, l + 30, t);
        setcolor(BLACK);
        rectangle(l + 14, t - 10, l + 30, t);
      }
    }
  }
}

void drawTowerCrane()
{
  int roofX = toScreenX(buildings[0].x + buildings[0].w);
  int mastX = toScreenX(4.0);
  int roofY = toScreenY(buildings[0].y + buildings[0].h);
  int boomY = toScreenY(anchors[0].y);
  int boomLeft = toScreenX(1.0), boomRight = toScreenX(14.0);
  int anchorX = toScreenX(anchors[0].x);
  setcolor(visualMode == DAY_MODE ? COLOR(48, 48, 58) : COLOR(95, 116, 150));
  setlinestyle(SOLID_LINE, 0, 3);
  line(mastX, roofY, mastX, boomY);
  line(boomLeft, boomY, boomRight, boomY);
  setlinestyle(SOLID_LINE, 0, 1);
  for (int x = boomLeft; x + 22 < boomRight; x += 22)
  {
    line(x, boomY, x + 11, boomY - 8);
    line(x + 11, boomY - 8, x + 22, boomY);
  }
  line(mastX, roofY, anchorX, boomY);
  line(mastX, roofY, boomLeft, boomY);
  line(roofX - 2, roofY - 2, roofX + 18, roofY - 2);
  setfillstyle(SOLID_FILL, COLOR(245, 180, 50));
  setcolor(BLACK);
  fillellipse(anchorX, boomY, 5, 5);
  setcolor(COLOR(255, 235, 155));
  circle(anchorX, boomY, 7);
}

void drawAnchorStructures()
{
  const int baseBuildings[NUM_ANCHORS] = {-1, 1, 3, 4, 5};
  const double baseX[NUM_ANCHORS] = {0.0, 24.0, 54.0, 78.0, 100.0};
  int steel = visualMode == DAY_MODE ? COLOR(58, 68, 80) : COLOR(91, 116, 151);
  int edge = visualMode == DAY_MODE ? COLOR(115, 125, 137) : COLOR(137, 161, 193);
  for (int i = 1; i < NUM_ANCHORS; i++)
  {
    const Building &building = buildings[baseBuildings[i]];
    int bx = toScreenX(baseX[i]);
    int by = toScreenY(building.y + building.h);
    int ax = toScreenX(anchors[i].x);
    int ay = toScreenY(anchors[i].y);
    int mastWidth = 3;

    setcolor(steel);
    setlinestyle(SOLID_LINE, 0, 2);
    line(bx - mastWidth, by, ax, ay);
    line(bx + mastWidth, by, ax, ay);
    line(bx - 8, by, bx + 8, by);
    for (int y = by - 22; y > ay + 8; y -= 28)
    {
      double t = (double)(by - y) / (double)(by - ay);
      int leftX = (int)(bx - mastWidth + (ax - bx + mastWidth) * t);
      int rightX = (int)(bx + mastWidth + (ax - bx - mastWidth) * t);
      int nextY = y - 28 > ay ? y - 28 : ay;
      double nextT = (double)(by - nextY) / (double)(by - ay);
      int nextLeftX = (int)(bx - mastWidth + (ax - bx + mastWidth) * nextT);
      int nextRightX = (int)(bx + mastWidth + (ax - bx - mastWidth) * nextT);
      line(leftX, y, nextRightX, nextY);
      line(rightX, y, nextLeftX, nextY);
      setcolor(edge);
      line(leftX, y, rightX, y);
      setcolor(steel);
    }
    setlinestyle(SOLID_LINE, 0, 1);
    setcolor(edge);
    line(bx - 8, by - 2, bx + 8, by - 2);
    if (visualMode == NIGHT_MODE && sin(animT * 2.2 + i * 1.4) > 0.55)
    {
      setfillstyle(SOLID_FILL, COLOR(235, 65, 55));
      fillellipse(ax, ay - 8, 2, 2);
    }
  }
}

void drawStreetLights()
{
  const double xs[7] = {9, 29, 48, 69, 89, 108, 119};
  int gt = toScreenY(GROUND_Y);
  for (int k = 0; k < 7; k++)
  {
    int x = toScreenX(xs[k]);
    if (visualMode == NIGHT_MODE)
    {
      setfillstyle(SOLID_FILL, COLOR(48, 44, 38));
      fillellipse(x + 8, gt + 25, 20, 9);
      setfillstyle(SOLID_FILL, COLOR(65, 57, 43));
      fillellipse(x + 8, gt + 23, 12, 5);
    }
    setcolor(visualMode == DAY_MODE ? COLOR(30, 30, 36) : COLOR(78, 89, 111));
    line(x, gt, x, gt - 26);
    line(x + 1, gt, x + 1, gt - 26);
    line(x, gt - 26, x + 7, gt - 26);
    int glow = visualMode == NIGHT_MODE
                   ? (int)(45.0 + 25.0 * (0.5 + 0.5 * sin(animT * 2.0 + k)))
                   : (int)(15.0 + 8.0 * (0.5 + 0.5 * sin(animT * 2.0 + k)));
    setcolor(visualMode == DAY_MODE ? COLOR(255, 225, 130) : COLOR(255, 214, 125));
    setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(255, 225, 160) : COLOR(255, 218, 145));
    fillellipse(x + 8, gt - 24, 3, 2);
    setcolor(visualMode == DAY_MODE ? COLOR(255, 215, 125) : COLOR(255, 202 + glow / 5, 120));
    circle(x + 8, gt - 24, 5 + (int)(2.0 * (0.5 + 0.5 * sin(animT * 2.0 + k))));
  }
}

void drawMarvelBanner() // Decorative roadside advertising board.
{
  int gt = toScreenY(GROUND_Y);
  int x0 = 1, x1 = 103, yt = gt - 92, yb = gt - 52; // board; building 1 starts at x = 106 px
  int board = COLOR(200, 20, 30);
  setcolor(COLOR(60, 60, 70));
  setlinestyle(SOLID_LINE, 0, 3);
  line(18, yb, 18, gt);
  line(86, yb, 86, gt);
  setlinestyle(SOLID_LINE, 0, 1);
  setfillstyle(SOLID_FILL, board);
  bar(x0, yt, x1, yb);
  setcolor(WHITE);
  rectangle(x0, yt, x1, yb);
  setbkcolor(board);
  settextstyle(DEFAULT_FONT, HORIZ_DIR, 2);
  outtextxy(x0 + 3 + (x1 - x0 - 6 - 96) / 2, yt + 4, (char *)"MARVEL"); // 6 chars * 16 px = 96 px
  settextstyle(DEFAULT_FONT, HORIZ_DIR, 1);
  setbkcolor(BLACK);
  setfillstyle(SOLID_FILL, COLOR(60, 60, 70)); // small foot plates
  bar(12, gt - 3, 24, gt);
  bar(80, gt - 3, 92, gt);
}

void drawCars() // decorative only
{
  const double x0[5] = {10, 36, 61, 85, 110}, v[5] = {9, -7, 6, -8, 5};
  const int lane[5] = {1, 0, 1, 0, 1};
  const int col[5][3] = {{200, 50, 50}, {240, 190, 50}, {60, 130, 210}, {70, 175, 125}, {190, 90, 205}};
  int gt = toScreenY(GROUND_Y);
  for (int k = 0; k < 5; k++)
  {
    int cx = toScreenX(wrapX(x0[k], v[k], animT));
    int by = lane[k] ? VIEW_H - 7 : gt + 34;
    setfillstyle(SOLID_FILL, visualMode == DAY_MODE
                                 ? COLOR(col[k][0], col[k][1], col[k][2])
                                 : COLOR(col[k][0] * 3 / 4, col[k][1] * 3 / 4, col[k][2] * 4 / 5));
    bar(cx - 14, by - 8, cx + 14, by - 2);
    bar(cx - 8, by - 13, cx + 7, by - 8);
    setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(170, 210, 235) : COLOR(89, 126, 151));
    bar(cx - 6, by - 12, cx + 5, by - 9);
    setcolor(COLOR(20, 20, 20));
    setfillstyle(SOLID_FILL, COLOR(20, 20, 20));
    fillellipse(cx - 8, by - 2, 3, 3);
    fillellipse(cx + 8, by - 2, 3, 3);
    if (visualMode == NIGHT_MODE)
    {
      int front = v[k] > 0 ? cx + 12 : cx - 12;
      int rear = v[k] > 0 ? cx - 13 : cx + 13;
      setfillstyle(SOLID_FILL, COLOR(255, 235, 175));
      fillellipse(front, by - 7, 2, 2);
      setfillstyle(SOLID_FILL, COLOR(245, 55, 48));
      fillellipse(rear, by - 6, 2, 2);
      setcolor(COLOR(112, 105, 78));
      line(front, by - 7, front + (v[k] > 0 ? 13 : -13), by - 9);
    }
  }
}

void drawPedestrians()
{
  const double starts[7] = {7, 24, 43, 62, 82, 101, 116};
  const double speeds[7] = {0.8, -0.55, 0.65, -0.75, 0.5, -0.6, 0.7};
  const int dayCoats[7] = {COLOR(45, 70, 145), COLOR(150, 55, 65), COLOR(45, 120, 90),
                           COLOR(130, 85, 45), COLOR(85, 65, 145), COLOR(35, 115, 145), COLOR(145, 80, 110)};
  const int nightCoats[7] = {COLOR(82, 130, 220), COLOR(222, 90, 106), COLOR(74, 180, 130),
                             COLOR(205, 143, 82), COLOR(148, 120, 220), COLOR(76, 174, 210), COLOR(218, 118, 160)};
  int footY = toScreenY(GROUND_Y) + 12;
  for (int i = 0; i < 7; i++)
  {
    int x = toScreenX(wrapX(starts[i], speeds[i], animT));
    double phase = animT * 7.0 * (speeds[i] < 0 ? -1.0 : 1.0) + i * 1.7;
    int stride = (int)(3.0 * sin(phase));
    setcolor(visualMode == DAY_MODE ? COLOR(35, 35, 45) : COLOR(135, 150, 176));
    setlinestyle(SOLID_LINE, 0, 2);
    line(x, footY - 10, x - 3 + stride, footY);
    line(x, footY - 10, x + 3 - stride, footY);
    line(x, footY - 19, x - 5, footY - 12 + stride);
    line(x, footY - 19, x + 5, footY - 12 - stride);
    setlinestyle(SOLID_LINE, 0, 1);
    setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? dayCoats[i] : nightCoats[i]);
    bar(x - 3, footY - 21, x + 3, footY - 10);
    setfillstyle(SOLID_FILL, visualMode == DAY_MODE ? COLOR(232, 185, 145) : COLOR(244, 208, 177));
    fillellipse(x, footY - 25, 3, 3);
  }
}

void drawTrafficSignals()
{
  int gt = toScreenY(GROUND_Y);
  const int xs[2] = {toScreenX(42), toScreenX(94)};
  for (int i = 0; i < 2; i++)
  {
    setcolor(COLOR(45, 48, 56));
    line(xs[i], gt + 14, xs[i], gt + 3);
    setfillstyle(SOLID_FILL, COLOR(40, 42, 48));
    bar(xs[i] - 4, gt - 5, xs[i] + 4, gt + 5);
    setfillstyle(SOLID_FILL, (int(animT * 1.3 + i) % 3 == 0) ? COLOR(220, 55, 45) : COLOR(65, 75, 55));
    fillellipse(xs[i], gt - 2, 2, 2);
    setfillstyle(SOLID_FILL, (int(animT * 1.3 + i) % 3 == 1) ? COLOR(245, 205, 55) : COLOR(80, 75, 45));
    fillellipse(xs[i], gt + 1, 2, 2);
    setfillstyle(SOLID_FILL, (int(animT * 1.3 + i) % 3 == 2) ? COLOR(65, 205, 100) : COLOR(45, 75, 55));
    fillellipse(xs[i], gt + 4, 2, 2);
  }
}

void drawGoalPad() // Draws the landing strip used by the success test.
{
  int l = toScreenX(goalPoint.x - goalHalf), r = toScreenX(goalPoint.x + goalHalf), t = toScreenY(goalPoint.y);
  setfillstyle(SOLID_FILL, COLOR(40, 200, 90));
  bar(l, t - 4, r, t);
  setfillstyle(SOLID_FILL, COLOR(150, 255, 170));
  bar(l + 2, t - 2, r - 2, t - 1);
  setcolor(WHITE);
  line(l, t - 4, l, t - 12);
  line(r, t - 4, r, t - 12);
  int px = (l + r) / 2;
  line(px, t - 4, px, t - 28);
  setcolor(RED);
  setfillstyle(SOLID_FILL, RED);
  int tri[6] = {px, t - 28, px + 14, t - 23, px, t - 18};
  fillpoly(3, tri);
  const char *label = "SAFE ZONE";
  if ((missionStage == MISSION_INTRO || missionStage == STAGE_1_REACH_CIVILIAN) &&
      goalBuilding == RESCUE_BUILDING)
    label = "RESCUE";
  else if (missionStage == STAGE_1_REACH_CIVILIAN)
    label = "ROUTE";
  labelBox(px, t - 52, label, WHITE, COLOR(20, 90, 50));
}

void drawRescueHazards()
{
  const Building &building = buildings[RESCUE_BUILDING];
  int roofY = toScreenY(building.y + building.h);
  int fireX = toScreenX(building.x + 2.0);
  int flicker = (int)(3.0 * sin(animT * 13.0));
  setfillstyle(SOLID_FILL, COLOR(255, 75, 20));
  fillellipse(fireX, roofY - 5, 6, 8 + flicker);
  setfillstyle(SOLID_FILL, COLOR(255, 205, 40));
  fillellipse(fireX + 1, roofY - 4, 3, 5 + flicker / 2);
  setfillstyle(SOLID_FILL, COLOR(105, 105, 112));
  setcolor(COLOR(135, 135, 145));
  for (int puff = 0; puff < 4; puff++)
  {
    int x = fireX + 4 + (int)(sin(animT * 1.8 + puff) * (4 + puff * 2));
    int y = roofY - 17 - puff * 12 - (int)(fmod(animT * 9.0 + puff * 7.0, 8.0));
    fillellipse(x, y, 4 + puff, 3 + puff / 2);
  }
  labelBox(fireX, roofY - 52, "SOS", WHITE, COLOR(175, 30, 30));
}

void drawCivilian()
{
  if (missionStage != MISSION_INTRO && missionStage != STAGE_1_REACH_CIVILIAN)
    return;
  int x = toScreenX(civilianPoint.x);
  int roof = toScreenY(buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h);
  setcolor(COLOR(35, 35, 45));
  setlinestyle(SOLID_LINE, 0, 2);
  line(x, roof - 5, x - 3, roof + 2);
  line(x, roof - 5, x + 3, roof + 2);
  line(x, roof - 13, x - 5, roof - 7);
  line(x, roof - 13, x + 5, roof - 7);
  setlinestyle(SOLID_LINE, 0, 1);
  setfillstyle(SOLID_FILL, COLOR(235, 190, 145));
  fillellipse(x, roof - 18, 4, 4);
  setfillstyle(SOLID_FILL, COLOR(235, 190, 35));
  bar(x - 4, roof - 14, x + 4, roof - 5);
  labelBox(x, roof - 45, "CIVILIAN", WHITE, COLOR(30, 65, 110));
}

void drawStartGoal()
{
  int sx = toScreenX(startPoint.x), sy = toScreenY(startPoint.y);
  labelBox(sx, sy + 18, "TOWER START", GREEN, COLOR(20, 25, 45));
  drawGoalPad();
  drawCivilian();
}

void drawAnchors()
{
  char label[8];
  for (int i = 0; i < NUM_ANCHORS; i++)
  {
    int sx = toScreenX(anchors[i].x), sy = toScreenY(anchors[i].y);
    if (i == selAnchor)
    {
      int glow = visualMode == NIGHT_MODE ? COLOR(75, 135, 190) : COLOR(95, 140, 180);
      int point = i == attachedAnchor ? COLOR(80, 235, 155) : COLOR(255, 220, 95);
      setcolor(glow);
      circle(sx, sy, 17 + (int)(1.5 * (0.5 + 0.5 * sin(animT * 2.0))));
      setcolor(i == attachedAnchor ? COLOR(145, 255, 205) : WHITE);
      circle(sx, sy, 12);
      circle(sx, sy, 9);
      line(sx - 16, sy, sx - 11, sy);
      line(sx + 11, sy, sx + 16, sy);
      line(sx, sy - 16, sx, sy - 11);
      line(sx, sy + 11, sx, sy + 16);
      setfillstyle(SOLID_FILL, point);
      fillellipse(sx, sy, 4, 4);
      sprintf(label, "A%d", i + 1);
      labelBox(sx, sy - 37, label, WHITE, visualMode == NIGHT_MODE
                                              ? COLOR(14, 22, 43)
                                              : COLOR(20, 25, 45));
    }
    else if (i == attachedAnchor)
    {
      setcolor(COLOR(100, 220, 180));
      circle(sx, sy, 7);
      setfillstyle(SOLID_FILL, COLOR(100, 220, 180));
      fillellipse(sx, sy, 3, 3);
    }
    else
    {
      setcolor(visualMode == NIGHT_MODE ? COLOR(95, 122, 160) : COLOR(100, 112, 132));
      setfillstyle(SOLID_FILL, visualMode == NIGHT_MODE
                                   ? COLOR(90, 125, 165)
                                   : COLOR(130, 140, 155));
      fillellipse(sx, sy, 2, 2);
    }
  }
}

bool needsRescueRoofClearanceForA5()
{
  return missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried &&
         rescueTakeoffPending && mode == M_STAND &&
         landedOn == RESCUE_BUILDING && selAnchor == 4;
}

void drawAnchorPreview()
{
  if ((mode != M_STAND && mode != M_FLIGHT) || attachedAnchor >= 0)
    return;
  int previewAnchor = needsRescueRoofClearanceForA5() ? 3 : selAnchor;
  Swing preview;
  if (!makeSwing(previewAnchor, body, preview) || !ropeClear(previewAnchor, body))
    return;
  int anchorX = toScreenX(anchors[previewAnchor].x);
  int anchorY = toScreenY(anchors[previewAnchor].y);
  int bodyX = toScreenX(body.x);
  int bodyY = toScreenY(body.y);
  setcolor(visualMode == NIGHT_MODE ? COLOR(175, 205, 235) : COLOR(145, 165, 190));
  setlinestyle(DOTTED_LINE, 0, 1);
  line(anchorX, anchorY, bodyX, bodyY);
  setlinestyle(SOLID_LINE, 0, 1);
}

// Draw the planned route through each swing and flight to landing.
// Drawn above buildings/background and below the character. Toggle with V.
void drawGhost()
{
  if (!showPaths || bestTrace.size() < 2)
    return;
  size_t n = bestTrace.size();
  setcolor(COLOR(0, 150, 165)); // faint rope previews at every attach / release moment
  for (size_t i = 1; i < n; i++)
  {
    int a0 = bestTrace[i - 1].anchor, a1 = bestTrace[i].anchor;
    if (a0 == a1)
      continue;
    if (a1 >= 0)
      line(toScreenX(anchors[a1].x), toScreenY(anchors[a1].y), toScreenX(bestTrace[i].x), toScreenY(bestTrace[i].y));
    if (a0 >= 0)
      line(toScreenX(anchors[a0].x), toScreenY(anchors[a0].y), toScreenX(bestTrace[i - 1].x), toScreenY(bestTrace[i - 1].y));
  }
  setcolor(ROUTE_COL);
  setfillstyle(SOLID_FILL, ROUTE_COL);
  int lastX = -1000, lastY = -1000; // one dot every ~7 pixels along the whole path
  for (size_t i = 0; i < n; i++)
  {
    int x = toScreenX(bestTrace[i].x), y = toScreenY(bestTrace[i].y);
    int dx = x - lastX, dy = y - lastY;
    if (dx * dx + dy * dy >= 49 || i + 1 == n)
    {
      fillellipse(x, y, 2, 2);
      lastX = x;
      lastY = y;
    }
  }
  circle(toScreenX(bestTrace[n - 1].x), toScreenY(bestTrace[n - 1].y), 7); // planned landing
}

void drawTrail() // actual path (fading) + predicted landing
{
  size_t n = trail.size();
  for (size_t i = 1; i < n; i++)
  {
    double f = 0.25 + 0.75 * (double)i / (double)n;
    setcolor(COLOR((int)(110 + 145 * f), (int)(150 - 10 * f), (int)(215 - 215 * f)));
    line(toScreenX(trail[i - 1].x), toScreenY(trail[i - 1].y), toScreenX(trail[i].x), toScreenY(trail[i].y));
  }
  if (showPaths && hasPred)
  {
    setcolor(LIGHTRED);
    for (size_t i = 1; i < predPath.size(); i++)
      if (i % 2 == 0)
        line(toScreenX(predPath[i - 1].x), toScreenY(predPath[i - 1].y), toScreenX(predPath[i].x), toScreenY(predPath[i].y));
    int px = toScreenX(predLandX), py = toScreenY(GROUND_Y);
    line(px - 5, py - 5, px + 5, py + 5);
    line(px - 5, py + 5, px + 5, py - 5);
  }
}

void drawRope() // the drawn strand uses the same anchor and body coordinates as the swing state
{
  if ((mode != M_SWING && mode != M_REPLAY) || attachedAnchor < 0)
    return;
  setcolor(visualMode == NIGHT_MODE ? COLOR(240, 246, 255) : WHITE);
  setlinestyle(SOLID_LINE, 0, 1);
  line(toScreenX(anchors[attachedAnchor].x), toScreenY(anchors[attachedAnchor].y),
       toScreenX(body.x), toScreenY(body.y));
  setfillstyle(SOLID_FILL, WHITE);
  fillellipse(toScreenX(body.x), toScreenY(body.y), 1, 1);
}

// Spider-Man vector art in a rotated local frame.
struct CharFrame
{
  int cx, cy;
  double ux, uy, off;
}; // (ux,uy) = body "up" in screen space
const double CHAR_K = 0.75;
// local (a = along up, b = to the right) -> screen
int cfx(const CharFrame &f, double a, double b) { return f.cx + (int)floor((a * CHAR_K + f.off) * f.ux + b * CHAR_K * (-f.uy) + 0.5); }
int cfy(const CharFrame &f, double a, double b) { return f.cy + (int)floor((a * CHAR_K + f.off) * f.uy + b * CHAR_K * f.ux + 0.5); }

void cLimb(const CharFrame &f, double a1, double b1, double a2, double b2, int col)
{
  setcolor(col);
  setlinestyle(SOLID_LINE, 0, 3);
  line(cfx(f, a1, b1), cfy(f, a1, b1), cfx(f, a2, b2), cfy(f, a2, b2));
  setlinestyle(SOLID_LINE, 0, 1);
}
void cLine(const CharFrame &f, double a1, double b1, double a2, double b2, int col)
{
  setcolor(col);
  line(cfx(f, a1, b1), cfy(f, a1, b1), cfx(f, a2, b2), cfy(f, a2, b2));
}
void cBall(const CharFrame &f, double a, double b, int r, int fill)
{
  setcolor(BLACK);
  setfillstyle(SOLID_FILL, fill);
  fillellipse(cfx(f, a, b), cfy(f, a, b), r, r);
}
void cQuad(const CharFrame &f, double a1, double b1, double a2, double b2, double a3, double b3, double a4, double b4, int fill)
{
  int p[8] = {cfx(f, a1, b1), cfy(f, a1, b1), cfx(f, a2, b2), cfy(f, a2, b2),
              cfx(f, a3, b3), cfy(f, a3, b3), cfx(f, a4, b4), cfy(f, a4, b4)};
  setfillstyle(SOLID_FILL, fill);
  setcolor(BLACK);
  fillpoly(4, p);
}

void drawCharacter()
{
  CharFrame f;
  f.cx = toScreenX(body.x);
  f.cy = toScreenY(body.y);
  f.ux = 0.0;
  f.uy = -1.0;
  f.off = 11.0; // standing: feet rest on the bottom of the collision circle
  int pose = 0; // 0 standing, 1 swinging, 2 flying
  double lean = 0.0;
  bool roped = (mode == M_SWING || mode == M_REPLAY) && attachedAnchor >= 0;
  bool flying = (mode == M_FLIGHT || mode == M_CRASHED || (mode == M_REPLAY && !roped));
  if (roped)
  {
    double dx = toScreenX(anchors[attachedAnchor].x) - f.cx, dy = toScreenY(anchors[attachedAnchor].y) - f.cy;
    double d = sqrt(dx * dx + dy * dy);
    if (d > 1e-6)
    {
      f.ux = dx / d;
      f.uy = dy / d;
    } // body tilts along the rope = follows the swing
    f.off = 2.0;
    pose = 1;
    lean = clampd(body.vx / 12.0, -1.0, 1.0);
  }
  else if (flying)
  {
    f.ux = clampd(body.vx * 0.04, -0.6, 0.6);
    f.uy = -sqrt(1.0 - f.ux * f.ux);
    f.off = 2.0;
    pose = 2;
    lean = clampd(body.vx / 12.0, -1.0, 1.0);
  }

  if (visualMode == NIGHT_MODE)
  {
    setcolor(COLOR(91, 128, 180));
    circle(f.cx, f.cy, 15);
  }

  for (int s = -1; s <= 1; s += 2) // blue legs + red boots
  {
    double fa, fb;
    if (pose == 0)
    {
      fa = -19;
      fb = s * 5;
    }
    else if (pose == 1)
    {
      fa = -17;
      fb = s * 3 - lean * 7;
    }
    else
    {
      fa = -15;
      fb = s * 7 - lean * 3;
    }
    cLimb(f, -8, s * 2.5, fa, fb, BLUE_SUIT);
    cBall(f, fa, fb, 3, RED_SUIT);
  }
  cQuad(f, 3, -5, 3, 5, -6, 3.5, -6, -3.5, RED_SUIT);      // red torso
  cQuad(f, -6, -3.5, -6, 3.5, -10, 3, -10, -3, BLUE_SUIT); // blue lower body
  cLine(f, 3, 0, -6, 0, BLACK);                            // web lines on the suit
  cLine(f, -4, -4.2, -4, 4.2, BLACK);
  cBall(f, 0, 0, 2, BLACK); // spider emblem
  for (int s = -1; s <= 1; s += 2)
  {
    cLine(f, 0, 0, 2.5, s * 5, BLACK);
    cLine(f, 0, 0, 0, s * 5, BLACK);
    cLine(f, 0, 0, -2.5, s * 5, BLACK);
  }
  for (int s = -1; s <= 1; s += 2) // red arms + red gloves
  {
    double ha, hb;
    if (pose == 0)
    {
      ha = -7;
      hb = s * 9;
    }
    else if (pose == 1)
    {
      ha = 17;
      hb = s * 1.5;
    }
    else
    {
      ha = 11;
      hb = s * 11;
    }
    cLimb(f, 1, s * 5, ha, hb, RED_SUIT);
    cBall(f, ha, hb, 2, RED_SUIT);
  }
  cBall(f, 9, 0, 6, RED_SUIT);    // head
  cLine(f, 9, 0, 14.5, 0, BLACK); // mask web lines
  cLine(f, 9, 0, 13, 5, BLACK);
  cLine(f, 9, 0, 13, -5, BLACK);
  cLine(f, 9, 0, 4.5, 5, BLACK);
  cLine(f, 9, 0, 4.5, -5, BLACK);
  setcolor(BLACK); // large white eyes, black outline
  setfillstyle(SOLID_FILL, WHITE);
  for (int s = -1; s <= 1; s += 2)
    fillellipse(cfx(f, 10, s * 4), cfy(f, 10, s * 4), 3, 4);
  if (civilianIsCarried())
  {
    int carryX = f.cx + 17, carryY = f.cy - 3;
    setcolor(COLOR(35, 35, 45));
    line(carryX, carryY + 1, carryX - 2, carryY + 8);
    line(carryX, carryY + 1, carryX + 3, carryY + 8);
    setfillstyle(SOLID_FILL, COLOR(245, 202, 155));
    fillellipse(carryX, carryY - 5, 3, 3);
    setfillstyle(SOLID_FILL, COLOR(245, 190, 45));
    bar(carryX - 3, carryY - 2, carryX + 3, carryY + 3);
  }
}

// Brief web attachment and release effects.
void drawFx()
{
  if (fxT <= 0)
    return;
  int x = toScreenX(fxPos.x), y = toScreenY(fxPos.y);
  int rad = 6 + (int)((0.35 - fxT) * 100);
  drawWebNet(x, y, rad, 8, 2, fxKind == 0 ? WHITE : ROUTE_COL);
}

// Goal celebration animation.
void drawCelebration()
{
  if (missionStage != MISSION_COMPLETE || celebT < 0)
    return;
  int cx = toScreenX(celebPos.x), cy = toScreenY(celebPos.y);
  double grow = celebT < 0.6 ? celebT / 0.6 : 1.0;
  int R = (int)(72 * grow);
  if (R >= 6)
    drawWebNet(cx, cy, R, 12, 3, COLOR(245, 248, 255));
  if (celebT < 1.2)
  {
    int rr = 12 + (int)(celebT * 150);
    setcolor(YELLOW);
    circle(cx, cy, rr);
    circle(cx, cy, rr + 3);
    setcolor(LIGHTGREEN);
    circle(cx, cy, rr / 2);
  }
  if (celebT < 0.3)
  {
    setcolor(WHITE);
    rectangle(1, 1, VIEW_W - 2, VIEW_H - 2);
    rectangle(2, 2, VIEW_W - 3, VIEW_H - 3);
    rectangle(3, 3, VIEW_W - 4, VIEW_H - 4);
  }
}

// Comic-style crash burst with a random phrase.
void drawCrashBurst()
{
  if (crashT <= 0)
    return;
  const char *txt = PHRASES[crashPhrase];
  int len = (int)strlen(txt);
  int size = (16 * len <= 112) ? 2 : 1;
  int tw = (size == 2 ? 16 : 8) * len, th = (size == 2 ? 32 : 16);
  int R = tw / 2 + 34;
  double age = CRASH_BURST_SECONDS - crashT;
  double sc = age < 0.2 ? 0.4 + 3.0 * age : 1.0; // quick pop-in
  int cx = toScreenX(crashPos.x), cy = toScreenY(crashPos.y) - R - 8;
  if (cx < R + 4)
    cx = R + 4;
  if (cx > VIEW_W - R - 4)
    cx = VIEW_W - R - 4;
  if (cy < R + 4)
    cy = R + 4;
  int Ro = (int)(R * sc), Ri = (int)(R * sc * 0.68);
  int pts[48], sh[48];
  for (int i = 0; i < 24; i++)
  {
    double a = PI * i / 12.0 + 0.13;
    int rr = (i % 2 == 0) ? Ro : Ri;
    pts[2 * i] = cx + (int)(rr * cos(a));
    pts[2 * i + 1] = cy - (int)(rr * sin(a));
    sh[2 * i] = pts[2 * i] + 4;
    sh[2 * i + 1] = pts[2 * i + 1] + 4;
  }
  int burst = COLOR(255, 225, 40);
  setcolor(BLACK);
  setfillstyle(SOLID_FILL, BLACK);
  fillpoly(24, sh); // hard comic shadow
  setcolor(COLOR(220, 30, 40));
  setfillstyle(SOLID_FILL, burst);
  fillpoly(24, pts);
  if (sc >= 1.0)
  {
    setbkcolor(burst);
    setcolor(COLOR(215, 25, 35));
    settextstyle(DEFAULT_FONT, HORIZ_DIR, size);
    outtextxy(cx - tw / 2, cy - th / 2, (char *)txt);
    settextstyle(DEFAULT_FONT, HORIZ_DIR, 1);
    setbkcolor(BLACK);
  }
}

// slim banner at the very top (does not cover anchors); details go to the side bar
void drawBanner()
{
  if (missionStage == MISSION_COMPLETE)
  {
    int cx = VIEW_W / 2, w = 17 * 16;
    int bg = COLOR(10, 70, 35);
    setfillstyle(SOLID_FILL, bg);
    bar(cx - w / 2 - 14, 2, cx + w / 2 + 14, 38);
    setcolor(GREEN);
    rectangle(cx - w / 2 - 14, 2, cx + w / 2 + 14, 38);
    setbkcolor(bg);
    setcolor(WHITE);
    settextstyle(DEFAULT_FONT, HORIZ_DIR, 2);
    outtextxy(cx - w / 2, 4, (char *)"MISSION COMPLETE!");
    settextstyle(DEFAULT_FONT, HORIZ_DIR, 1);
    setbkcolor(BLACK);
  }
}

// ===== Arcade menus: START MENU, HOW TO PLAY, MISSION FAILED =====
// These screens sit in front of the existing gameplay. They never call the
// physics, search or replay code; they only start, restart or leave a mission
// through resetMission() / beginMission(), exactly like the R key and intro do.
enum AppScreen
{
  APP_MAIN_MENU,
  APP_HOW_TO_PLAY,
  APP_GAMEPLAY
};
enum MenuAction
{
  MENU_ACTION_NONE,
  MENU_ACTION_START,
  MENU_ACTION_HOW_TO,
  MENU_ACTION_BACK,
  MENU_ACTION_RETRY,
  MENU_ACTION_MAIN_MENU,
  MENU_ACTION_NEXT_MISSION,
  MENU_ACTION_REPLAY,
  MENU_ACTION_EXIT
};
AppScreen appScreen = APP_MAIN_MENU; // the application launches on the start menu
int menuSelection = 0, failSelection = 0, completeSelection = 0;

const char *const GAME_TITLE = "CITY RESCUE: WEB GUARDIAN";
const char *const TITLE_LINE_1 = "CITY RESCUE:"; // GAME_TITLE split over two lines
const char *const TITLE_LINE_2 = "WEB GUARDIAN";
const int MENU_ITEM_COUNT = 3;
const char *const MAIN_MENU_LABELS[MENU_ITEM_COUNT] = {"START GAME", "HOW TO PLAY", "EXIT GAME"};
const char *const FAILURE_MENU_LABELS[MENU_ITEM_COUNT] = {"RETRY MISSION", "MAIN MENU", "EXIT GAME"};
const char *const MAIN_MENU_SUBTITLE = "THE CITY NEEDS YOU";
const char *const MAIN_MENU_FOOTER = "UP/DOWN: NAVIGATE   ENTER: SELECT   ESC: EXIT";
const char *const HOW_TO_TITLE = "HOW TO PLAY";
const char *const HOW_TO_FOOTER = "ENTER / ESC: BACK TO MENU";
const char *const FAILURE_TITLE = "MISSION FAILED!";
const char *const FAILURE_FOOTER = "UP/DOWN: NAVIGATE   ENTER: SELECT   ESC: MAIN MENU";
const char *const FAILURE_CARRIED_TEXT = "THE CIVILIAN WAS ABOARD - TRY AGAIN!";
const char *const FAILURE_WAITING_TEXT = "THE CIVILIAN IS STILL WAITING!";
const int COMPLETE_ITEM_COUNT = 4;
const char *const COMPLETE_MENU_LABELS[COMPLETE_ITEM_COUNT] = {"NEXT MISSION", "REPLAY", "MAIN MENU", "EXIT GAME"};
const char *const COMPLETE_TITLE = "MISSION COMPLETE!";
const char *const COMPLETE_FOOTER = "UP/DOWN: NAVIGATE   ENTER: SELECT   ESC: MAIN MENU";
const char *const NEW_RECORD_TEXT = "NEW PERSONAL BEST!";
const char *const RECORD_SAVE_FAILED_TEXT = "RECORDS COULD NOT BE SAVED";
const double COMPLETE_SCREEN_DELAY = 1.5; // celebration + success audio play first

// The controls below are the gameplay keys handled in main(); keep them in sync.
struct HowToControl
{
  const char *key, *action;
};
const int HOW_TO_CONTROL_COUNT = 17;
const HowToControl HOW_TO_CONTROLS[HOW_TO_CONTROL_COUNT] = {
    {"SPACE", "ATTACH / RELEASE WEB"}, {"LEFT/RIGHT", "SELECT ANCHOR"},
    {"UP/DOWN", "CHANGE RELEASE ANGLE"}, {"E", "RESCUE CIVILIAN"},
    {"ENTER", "PLAN ROUTE TO OBJECTIVE"}, {"X", "REPLAY / STOP ROUTE"},
    {"V", "SHOW / HIDE ROUTE"}, {"Q", "AUTO-RELEASE ASSIST"},
    {"P", "PAUSE / RESUME"}, {"N", "STEP 0.05 S (PAUSED)"},
    {"M", "SLOW MOTION"}, {"R", "RESTART MISSION"},
    {"Y", "DAY / NIGHT"},
    {"F", "MAXIMIZE / RESTORE"}, {"S", "SOUND EFFECTS ON/OFF"},
    {"B", "CITY AMBIENCE ON/OFF"}, {"ESC", "EXIT GAME"}};
const int HOW_TO_KEY_CHARS = 10, HOW_TO_ACTION_CHARS = 23, HOW_TO_COLUMN_GAP = 3;
const int HOW_TO_LINE_CHARS = 2 * (HOW_TO_KEY_CHARS + 1 + HOW_TO_ACTION_CHARS) + HOW_TO_COLUMN_GAP;
const int HOW_TO_GOAL_COUNT = 3;
const char *const HOW_TO_GOAL[HOW_TO_GOAL_COUNT] = {
    "SWING FROM THE TOWER AND LAND ON THE RESCUE ROOF.",
    "STAND BY THE CIVILIAN, PRESS E, THEN CARRY THEM",
    "TO THE GREEN SAFE ZONE BEFORE THE 60 S TIMER ENDS."};
const int HOW_TO_TIP_COUNT = 3;
const char *const HOW_TO_TIPS[HOW_TO_TIP_COUNT] = {
    "AVOID WALLS, THE STREET AND OTHER ROOFTOPS.",
    "ON THE RESCUE ROOF, PICKING A5 SWINGS ON A4 FIRST.",
    "SPACE OR ENTER SKIPS THE MISSION INTRO."};

// ---------- 5x7 pixel font (arcade typography, drawn with filled blocks) ----------
struct PixelGlyph
{
  char c;
  const char *rows; // 7 rows x 5 columns, '#' = lit pixel
};
const PixelGlyph PIXEL_FONT[] = {
    {'A', ".###." "#...#" "#...#" "#####" "#...#" "#...#" "#...#"},
    {'B', "####." "#...#" "#...#" "####." "#...#" "#...#" "####."},
    {'C', ".###." "#...#" "#...." "#...." "#...." "#...#" ".###."},
    {'D', "####." "#...#" "#...#" "#...#" "#...#" "#...#" "####."},
    {'E', "#####" "#...." "#...." "####." "#...." "#...." "#####"},
    {'F', "#####" "#...." "#...." "####." "#...." "#...." "#...."},
    {'G', ".###." "#...#" "#...." "#.###" "#...#" "#...#" ".####"},
    {'H', "#...#" "#...#" "#...#" "#####" "#...#" "#...#" "#...#"},
    {'I', ".###." "..#.." "..#.." "..#.." "..#.." "..#.." ".###."},
    {'J', "..###" "...#." "...#." "...#." "#..#." "#..#." ".##.."},
    {'K', "#...#" "#..#." "#.#.." "##..." "#.#.." "#..#." "#...#"},
    {'L', "#...." "#...." "#...." "#...." "#...." "#...." "#####"},
    {'M', "#...#" "##.##" "#.#.#" "#.#.#" "#...#" "#...#" "#...#"},
    {'N', "#...#" "#...#" "##..#" "#.#.#" "#..##" "#...#" "#...#"},
    {'O', ".###." "#...#" "#...#" "#...#" "#...#" "#...#" ".###."},
    {'P', "####." "#...#" "#...#" "####." "#...." "#...." "#...."},
    {'Q', ".###." "#...#" "#...#" "#...#" "#.#.#" "#..#." ".##.#"},
    {'R', "####." "#...#" "#...#" "####." "#.#.." "#..#." "#...#"},
    {'S', ".####" "#...." "#...." ".###." "....#" "....#" "####."},
    {'T', "#####" "..#.." "..#.." "..#.." "..#.." "..#.." "..#.."},
    {'U', "#...#" "#...#" "#...#" "#...#" "#...#" "#...#" ".###."},
    {'V', "#...#" "#...#" "#...#" "#...#" "#...#" ".#.#." "..#.."},
    {'W', "#...#" "#...#" "#...#" "#.#.#" "#.#.#" "#.#.#" ".#.#."},
    {'X', "#...#" "#...#" ".#.#." "..#.." ".#.#." "#...#" "#...#"},
    {'Y', "#...#" "#...#" ".#.#." "..#.." "..#.." "..#.." "..#.."},
    {'Z', "#####" "....#" "...#." "..#.." ".#..." "#...." "#####"},
    {'0', ".###." "#...#" "#..##" "#.#.#" "##..#" "#...#" ".###."},
    {'1', "..#.." ".##.." "..#.." "..#.." "..#.." "..#.." ".###."},
    {'2', ".###." "#...#" "....#" "...#." "..#.." ".#..." "#####"},
    {'3', "####." "....#" "....#" ".###." "....#" "....#" "####."},
    {'4', "...#." "..##." ".#.#." "#..#." "#####" "...#." "...#."},
    {'5', "#####" "#...." "####." "....#" "....#" "#...#" ".###."},
    {'6', ".###." "#...." "#...." "####." "#...#" "#...#" ".###."},
    {'7', "#####" "....#" "...#." "..#.." ".#..." ".#..." ".#..."},
    {'8', ".###." "#...#" "#...#" ".###." "#...#" "#...#" ".###."},
    {'9', ".###." "#...#" "#...#" ".####" "....#" "....#" ".###."},
    {'.', "....." "....." "....." "....." "....." ".##.." ".##.."},
    {',', "....." "....." "....." "....." ".##.." "..#.." ".#..."},
    {':', "....." ".##.." ".##.." "....." ".##.." ".##.." "....."},
    {'!', "..#.." "..#.." "..#.." "..#.." "..#.." "....." "..#.."},
    {'?', ".###." "#...#" "....#" "...#." "..#.." "....." "..#.."},
    {'-', "....." "....." "....." "#####" "....." "....." "....."},
    {'/', "....#" "....#" "...#." "..#.." ".#..." "#...." "#...."},
    {'\'', "..#.." "..#.." ".#..." "....." "....." "....." "....."},
    {'(', "...#." "..#.." ".#..." ".#..." ".#..." "..#.." "...#."},
    {')', ".#..." "..#.." "...#." "...#." "...#." "..#.." ".#..."},
    {'+', "....." "..#.." "..#.." "#####" "..#.." "..#.." "....."},
    {'<', "...#." "..#.." ".#..." "#...." ".#..." "..#.." "...#."},
    {'>', ".#..." "..#.." "...#." "....#" "...#." "..#.." ".#..."},
    {'=', "....." "....." "#####" "....." "#####" "....." "....."}};
const int PIXEL_FONT_COUNT = (int)(sizeof(PIXEL_FONT) / sizeof(PIXEL_FONT[0]));

const char *const SPIDER_SPRITE = // 11 x 9 spider emblem
    "#.........#" ".#..###..#." "..#.###.#.." "#..#####..#" ".#########."
    "#..#####..#" "..#.###.#.." ".#...#...#." "#.........#";
const char *const HEART_SPRITE = // 7 x 6 mission-status heart
    ".##.##." "#######" "#######" ".#####." "..###.." "...#...";
const char *const POINTER_RIGHT_SPRITE = // 4 x 7 selection pointer
    "#..." "##.." "###." "####" "###." "##.." "#...";
const char *const POINTER_LEFT_SPRITE =
    "...#" "..##" ".###" "####" ".###" "..##" "...#";

const char *findPixelGlyph(char c)
{
  if (c >= 'a' && c <= 'z')
    c = (char)(c - 'a' + 'A');
  for (int i = 0; i < PIXEL_FONT_COUNT; i++)
    if (PIXEL_FONT[i].c == c)
      return PIXEL_FONT[i].rows;
  return NULL;
}

bool pixelTextSupported(const char *s)
{
  for (; *s; s++)
    if (*s != ' ' && findPixelGlyph(*s) == NULL)
      return false;
  return true;
}

int pixelTextWidth(const char *s, int scale)
{
  int n = (int)strlen(s);
  return n > 0 ? (n * 6 - 1) * scale : 0;
}

// Largest scale <= wanted that keeps the text within maxWidth (never below 1).
int fitPixelScale(const char *s, int maxWidth, int wanted)
{
  int n = (int)strlen(s);
  int fit = n > 0 ? maxWidth / (n * 6) : wanted;
  int scale = wanted < fit ? wanted : fit;
  return scale < 1 ? 1 : scale;
}

int clampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Draws a block bitmap: optional drop shadow, optional dark outline, then the
// main colour with a lighter top band (the two-tone arcade highlight).
void drawPixelBits(int x, int y, const char *bits, int w, int h, int scale,
                   int mainCol, int lightCol, int outlineCol, int shadowCol)
{
  int o = scale / 3;
  int sh = scale / 2 > 0 ? scale / 2 : 1;
  for (int pass = 0; pass < 3; pass++)
  {
    if (pass == 0 && shadowCol < 0)
      continue;
    if (pass == 1 && (outlineCol < 0 || o == 0))
      continue;
    int grow = pass == 2 ? 0 : o;
    int off = pass == 0 ? sh : 0;
    if (pass == 0)
      setfillstyle(SOLID_FILL, shadowCol);
    else if (pass == 1)
      setfillstyle(SOLID_FILL, outlineCol);
    for (int r = 0; r < h; r++)
    {
      if (pass == 2)
        setfillstyle(SOLID_FILL, r < 2 && lightCol >= 0 ? lightCol : mainCol);
      for (int c = 0; c < w; c++)
        if (bits[r * w + c] == '#')
          bar(x + c * scale - grow + off, y + r * scale - grow + off,
              x + (c + 1) * scale - 1 + grow + off, y + (r + 1) * scale - 1 + grow + off);
    }
  }
}

void drawPixelText(int x, int y, const char *s, int scale, int mainCol,
                   int lightCol = -1, int outlineCol = -1, int shadowCol = -1)
{
  for (; *s; s++, x += 6 * scale)
  {
    const char *g = findPixelGlyph(*s);
    if (g != NULL)
      drawPixelBits(x, y, g, 5, 7, scale, mainCol, lightCol, outlineCol, shadowCol);
  }
}

void drawPixelTextCentered(int cx, int y, const char *s, int scale, int mainCol,
                           int lightCol = -1, int outlineCol = -1, int shadowCol = -1)
{
  drawPixelText(cx - pixelTextWidth(s, scale) / 2, y, s, scale, mainCol, lightCol, outlineCol, shadowCol);
}

struct PanelRect
{
  int l, t, r, b;
  int w() const { return r - l; }
  int h() const { return b - t; }
  int cx() const { return (l + r) / 2; }
};

PanelRect panelFromMargins(int W, int H, double fx, double fy)
{
  PanelRect p;
  p.l = (int)(W * fx);
  p.r = W - 1 - (int)(W * fx);
  p.t = (int)(H * fy);
  p.b = H - 1 - (int)(H * fy);
  return p;
}

struct MainMenuLayout
{
  PanelRect p;
  int small, footer, title, option, margin;
  int hudY, spiderY, title1Y, title2Y, subtitleY, strandY, optionY, optionStep, footerY;
};

MainMenuLayout computeMainMenuLayout(int W, int H)
{
  MainMenuLayout L;
  L.p = panelFromMargins(W, H, 0.07, 0.07);
  int pw = L.p.w(), ph = L.p.h();
  L.margin = pw / 25;
  L.small = fitPixelScale(MAIN_MENU_SUBTITLE, pw * 6 / 10, clampInt(ph / 170, 1, 3));
  L.footer = fitPixelScale(MAIN_MENU_FOOTER, pw * 9 / 10, L.small);
  L.title = fitPixelScale(TITLE_LINE_2, pw * 84 / 100, clampInt(ph * 26 / 100 / 16, 2, 14));
  L.title = fitPixelScale(TITLE_LINE_1, pw * 84 / 100, L.title);
  L.option = fitPixelScale(MAIN_MENU_LABELS[1], pw / 2, clampInt(ph / 112, 2, 6));
  L.hudY = L.p.t + ph * 6 / 100;
  L.spiderY = L.p.t + ph * 8 / 100;
  L.title1Y = L.p.t + ph * 17 / 100;
  L.title2Y = L.title1Y + 9 * L.title;
  L.subtitleY = L.title2Y + 7 * L.title + ph * 4 / 100;
  L.strandY = L.subtitleY + 7 * L.small + ph * 3 / 100;
  L.optionY = L.p.t + ph * 58 / 100;
  L.optionStep = ph * 95 / 1000 > 12 * L.option ? ph * 95 / 1000 : 12 * L.option;
  L.footerY = L.p.b - ph * 5 / 100 - 7 * L.footer;
  return L;
}

struct HowToLayout
{
  PanelRect p;
  int header, body, footer, headerY, bodyY, lineStep, footerY, x0, column2X;
};

HowToLayout computeHowToLayout(int W, int H)
{
  HowToLayout L;
  L.p = panelFromMargins(W, H, 0.06, 0.05);
  int pw = L.p.w(), ph = L.p.h();
  L.header = fitPixelScale(HOW_TO_TITLE, pw * 6 / 10, clampInt(ph / 95, 2, 8));
  L.footer = fitPixelScale(HOW_TO_FOOTER, pw * 9 / 10, clampInt(ph / 190, 1, 3));
  L.headerY = L.p.t + ph * 5 / 100;
  L.footerY = L.p.b - ph * 5 / 100 - 7 * L.footer;
  L.bodyY = L.headerY + 7 * L.header + ph * 5 / 100;
  const int lines = HOW_TO_GOAL_COUNT + 2 + (HOW_TO_CONTROL_COUNT + 1) / 2 + 1 + HOW_TO_TIP_COUNT;
  int byHeight = (L.footerY - ph * 3 / 100 - L.bodyY) / (lines * 10);
  int byWidth = (pw * 92 / 100) / (HOW_TO_LINE_CHARS * 6);
  L.body = clampInt(byHeight < byWidth ? byHeight : byWidth, 1, 4);
  L.lineStep = 10 * L.body;
  int freeSpace = (L.footerY - ph * 3 / 100 - L.bodyY) - lines * L.lineStep;
  if (freeSpace > 0)
    L.bodyY += freeSpace / 2; // centre the text block between title and footer
  L.x0 = L.p.cx() - HOW_TO_LINE_CHARS * 6 * L.body / 2;
  L.column2X = L.x0 + (HOW_TO_KEY_CHARS + 1 + HOW_TO_ACTION_CHARS + HOW_TO_COLUMN_GAP) * 6 * L.body;
  return L;
}

struct FailureLayout
{
  PanelRect p;
  int small, footer, title, option, margin;
  int hudY, titleY, reasonY, detailY, optionY, optionStep, footerY;
};

FailureLayout computeFailureLayout(int W, int H)
{
  FailureLayout L;
  L.p = panelFromMargins(W, H, 0.12, 0.09);
  int pw = L.p.w(), ph = L.p.h();
  L.margin = pw / 25;
  L.small = fitPixelScale("REASON: BUILDING COLLISION", pw * 88 / 100, clampInt(ph / 150, 1, 3));
  L.small = fitPixelScale(FAILURE_CARRIED_TEXT, pw * 88 / 100, L.small);
  L.footer = fitPixelScale(FAILURE_FOOTER, pw * 9 / 10, L.small);
  L.title = fitPixelScale(FAILURE_TITLE, pw * 84 / 100, clampInt(ph * 16 / 100 / 7, 2, 12));
  L.option = fitPixelScale(FAILURE_MENU_LABELS[0], pw / 2, clampInt(ph / 95, 2, 6));
  L.hudY = L.p.t + ph * 6 / 100;
  L.titleY = L.p.t + ph * 19 / 100;
  L.reasonY = L.titleY + 7 * L.title + ph * 6 / 100;
  L.detailY = L.reasonY + 11 * L.small;
  L.optionY = L.p.t + ph * 57 / 100;
  L.optionStep = ph * 105 / 1000;
  L.footerY = L.p.b - ph * 7 / 100 - 7 * L.footer;
  return L;
}

struct CompleteLayout
{
  PanelRect p;
  int small, footer, title, option, margin;
  int hudY, titleY, infoY, infoStep, optionY, optionStep, footerY;
};

CompleteLayout computeCompleteLayout(int W, int H)
{
  CompleteLayout L;
  L.p = panelFromMargins(W, H, 0.12, 0.04);
  int pw = L.p.w(), ph = L.p.h();
  L.margin = pw / 25;
  L.small = fitPixelScale("NEW PERSONAL BEST!  WAS 999.99 S", pw * 88 / 100, clampInt(ph / 150, 1, 3));
  L.footer = fitPixelScale(COMPLETE_FOOTER, pw * 9 / 10, L.small);
  L.title = fitPixelScale(COMPLETE_TITLE, pw * 84 / 100, clampInt(ph * 85 / 1000 / 7, 2, 12));
  L.option = fitPixelScale(COMPLETE_MENU_LABELS[0], pw / 2, clampInt(ph / 135, 2, 5));
  L.hudY = L.p.t + ph * 5 / 100;
  L.titleY = L.p.t + ph * 16 / 100;
  L.infoY = L.titleY + 7 * L.title + ph * 4 / 100;
  L.infoStep = 11 * L.small;
  L.optionY = L.p.t + ph * 58 / 100;
  L.optionStep = ph * 8 / 100 > 12 * L.option ? ph * 8 / 100 : 12 * L.option;
  L.footerY = L.p.b - ph * 5 / 100 - 7 * L.footer;
  return L;
}

// ---------- shared decorations ----------
const int MENU_NAVY = COLOR(9, 13, 38);
const int MENU_RED = COLOR(214, 32, 44);
const int MENU_RED_LIGHT = COLOR(255, 118, 112);
const int MENU_RED_DARK = COLOR(78, 6, 16);
const int MENU_BLUE = COLOR(38, 92, 228);
const int MENU_BLUE_LIGHT = COLOR(126, 172, 255);
const int MENU_BLUE_DARK = COLOR(4, 10, 46);
const int MENU_WEB = COLOR(68, 90, 158);
const int MENU_WEB_BRIGHT = COLOR(205, 220, 255);
const int MENU_TEXT = COLOR(222, 228, 244);
const int MENU_MUTED = COLOR(140, 156, 198);
const int MENU_GOLD = COLOR(255, 208, 72);

void fillRoundRect(int l, int t, int r, int b, int rad, int col)
{
  if (rad * 2 > r - l)
    rad = (r - l) / 2;
  if (rad * 2 > b - t)
    rad = (b - t) / 2;
  setfillstyle(SOLID_FILL, col);
  setcolor(col);
  bar(l + rad, t, r - rad, b);
  bar(l, t + rad, r, b - rad);
  fillellipse(l + rad, t + rad, rad, rad);
  fillellipse(r - rad, t + rad, rad, rad);
  fillellipse(l + rad, b - rad, rad, rad);
  fillellipse(r - rad, b - rad, rad, rad);
}

// Horizontal inset of a rounded rectangle's edge at coordinate v (exact circle corners).
int roundedInset(int v, int lo, int hi, int rad)
{
  int d = 0;
  if (v < lo + rad)
    d = lo + rad - v;
  else if (v > hi - rad)
    d = v - (hi - rad);
  else
    return 0;
  if (d >= rad)
    return rad;
  return (int)(rad - sqrt((double)rad * rad - (double)d * d) + 0.5);
}

// Quarter spider web anchored in a window corner; one ring shimmers over time.
void drawCornerWeb(int ox, int oy, int dx, int dy, int R, int phase)
{
  const int SPOKES = 6, RINGS = 5;
  int shimmer = 1 + (int)(animT * 1.6 + phase) % RINGS;
  setlinestyle(SOLID_LINE, 0, 1);
  setcolor(MENU_WEB);
  for (int i = 0; i <= SPOKES; i++)
  {
    double a = (PI / 2.0) * i / SPOKES;
    line(ox, oy, ox + dx * (int)(R * cos(a)), oy + dy * (int)(R * sin(a)));
  }
  for (int k = 1; k <= RINGS; k++)
  {
    double rr = R * k / (RINGS + 0.4);
    setcolor(k == shimmer ? MENU_WEB_BRIGHT : MENU_WEB);
    for (int i = 0; i < SPOKES; i++)
    {
      double a1 = (PI / 2.0) * i / SPOKES, a2 = (PI / 2.0) * (i + 1) / SPOKES, am = (a1 + a2) / 2.0;
      int x1 = ox + dx * (int)(rr * cos(a1)), y1 = oy + dy * (int)(rr * sin(a1));
      int x2 = ox + dx * (int)(rr * cos(a2)), y2 = oy + dy * (int)(rr * sin(a2));
      int xm = ox + dx * (int)(rr * 0.9 * cos(am)), ym = oy + dy * (int)(rr * 0.9 * sin(am)); // sag
      line(x1, y1, xm, ym);
      line(xm, ym, x2, y2);
    }
  }
}

void drawScreenCornerWebs()
{
  int R = (SCREEN_W < SCREEN_H ? SCREEN_W : SCREEN_H) * 17 / 100;
  drawCornerWeb(0, 0, 1, 1, R, 0);
  drawCornerWeb(SCREEN_W - 1, 0, -1, 1, R, 2);
  drawCornerWeb(0, SCREEN_H - 1, 1, -1, R, 3);
  drawCornerWeb(SCREEN_W - 1, SCREEN_H - 1, -1, -1, R, 1);
}

int panelRadius(const PanelRect &p) { return (p.w() < p.h() ? p.w() : p.h()) / 14; }
int panelBezel(const PanelRect &p) { int pad = panelRadius(p) / 2; return pad < 6 ? 6 : pad; }

// Arcade cabinet: perspective bezel around the CRT panel (start menu and how-to).
void drawCabinet(const PanelRect &p)
{
  int pad = panelBezel(p) + 4;
  int ol = p.l - pad, ot = p.t - pad, orr = p.r + pad, ob = p.b + pad;
  int W = SCREEN_W - 1, H = SCREEN_H - 1;
  int top[8] = {0, 0, W, 0, orr, ot, ol, ot};
  int bottom[8] = {0, H, W, H, orr, ob, ol, ob};
  int left[8] = {0, 0, ol, ot, ol, ob, 0, H};
  int right[8] = {W, 0, orr, ot, orr, ob, W, H};
  int cols[4] = {COLOR(20, 32, 86), COLOR(7, 12, 38), COLOR(13, 21, 60), COLOR(13, 21, 60)};
  int *polys[4] = {top, bottom, left, right};
  for (int i = 0; i < 4; i++)
  {
    setcolor(cols[i]);
    setfillstyle(SOLID_FILL, cols[i]);
    fillpoly(4, polys[i]);
  }
  setcolor(COLOR(38, 56, 118));
  setlinestyle(SOLID_LINE, 0, 2);
  line(0, 0, ol, ot);
  line(W, 0, orr, ot);
  line(0, H, ol, ob);
  line(W, H, orr, ob);
  setlinestyle(SOLID_LINE, 0, 1);
}

// CRT screen: bezel, red ring, navy glass, web watermark, grid, scanlines, glare.
void drawArcadePanel(const PanelRect &p, int bezelCol, int ringCol, int glareCol)
{
  int rad = panelRadius(p), pad = panelBezel(p);
  fillRoundRect(p.l - pad - 4, p.t - pad - 4, p.r + pad + 4, p.b + pad + 4, rad + pad + 4, BLACK);
  fillRoundRect(p.l - pad, p.t - pad, p.r + pad, p.b + pad, rad + pad, bezelCol);
  fillRoundRect(p.l - 4, p.t - 4, p.r + 4, p.b + 4, rad + 4, ringCol);
  fillRoundRect(p.l - 1, p.t - 1, p.r + 1, p.b + 1, rad + 1, BLACK);
  fillRoundRect(p.l, p.t, p.r, p.b, rad, MENU_NAVY);

  int cx = p.cx(), cy = (p.t + p.b) / 2;
  drawWebNet(cx, cy, p.h() * 42 / 100, 12, 4, COLOR(16, 25, 62)); // faint web watermark

  int cell = p.h() / 9 > 12 ? p.h() / 9 : 12;
  setcolor(COLOR(19, 29, 72));
  for (int x = p.l + cell; x < p.r - 2; x += cell)
  {
    int in = roundedInset(x, p.l, p.r, rad);
    line(x, p.t + in + 1, x, p.b - in - 1);
  }
  for (int y = p.t + cell; y < p.b - 2; y += cell)
  {
    int in = roundedInset(y, p.t, p.b, rad);
    line(p.l + in + 1, y, p.r - in - 1, y);
  }
  setcolor(COLOR(6, 9, 28));
  for (int y = p.t + 2; y < p.b - 1; y += 3)
  {
    int in = roundedInset(y, p.t, p.b, rad);
    line(p.l + in + 1, y, p.r - in - 1, y);
  }

  // glass reflections, top-left and bottom-right (as on the reference CRT)
  double rx = p.w() * 0.47, ry = p.h() * 0.45;
  setcolor(glareCol);
  for (int arcIndex = 0; arcIndex < 2; arcIndex++)
  {
    double a0 = arcIndex == 0 ? 1.12 * PI : 0.12 * PI, a1 = a0 + 0.26 * PI;
    for (int band = 0; band < 2; band++)
    {
      setlinestyle(SOLID_LINE, 0, band == 0 ? 3 : 1);
      double k = band == 0 ? 1.0 : 0.93;
      for (int s = 0; s < 12; s++)
      {
        double t0 = a0 + (a1 - a0) * s / 12.0, t1 = a0 + (a1 - a0) * (s + 1) / 12.0;
        line(cx + (int)(rx * k * cos(t0)), cy + (int)(ry * k * sin(t0)),
             cx + (int)(rx * k * cos(t1)), cy + (int)(ry * k * sin(t1)));
      }
    }
  }
  setlinestyle(SOLID_LINE, 0, 1);
}

// A single web strand that sags between two points, with knot dots.
void drawWebStrand(int x0, int x1, int y, int sag)
{
  setcolor(MENU_WEB);
  int segs = 16, px = x0, py = y;
  for (int i = 1; i <= segs; i++)
  {
    double t = (double)i / segs;
    int x = x0 + (int)((x1 - x0) * t), yy = y + (int)(sag * sin(PI * t));
    line(px, py, x, yy);
    px = x;
    py = yy;
  }
  setfillstyle(SOLID_FILL, MENU_WEB_BRIGHT);
  for (int i = 1; i < 4; i++)
  {
    double t = i / 4.0 + 0.04 * sin(animT * 1.3 + i);
    fillellipse(x0 + (int)((x1 - x0) * t), y + (int)(sag * sin(PI * t)), 1, 1);
  }
}

// Spider hanging on a thread from (cx, threadTop); bobs gently.
void drawHangingSpider(int cx, int threadTop, int y, int scale)
{
  int bob = (int)(sin(animT * 1.6) * 3.0 * scale);
  int top = y + bob;
  setcolor(MENU_TEXT);
  line(cx, threadTop, cx, top + scale);
  drawPixelBits(cx - 11 * scale / 2, top, SPIDER_SPRITE, 11, 9, scale,
                MENU_RED, MENU_RED_LIGHT, BLACK, -1);
}

// "RESCUES" label with a pixel heart and the saved total, right-aligned at `right`.
void drawRescueBadge(int right, int y, int scale)
{
  char count[16];
  snprintf(count, sizeof(count), "%d", records.totalRescues);
  drawPixelText(right - pixelTextWidth("RESCUES", scale), y, "RESCUES", scale, MENU_GOLD, -1, -1, BLACK);
  int heartScale = scale + 1, countWidth = pixelTextWidth(count, scale + 1);
  int rowY = y + 10 * scale;
  bool any = records.totalRescues > 0;
  drawPixelBits(right - countWidth - 3 * scale - 7 * heartScale, rowY, HEART_SPRITE, 7, 6, heartScale,
                any ? MENU_RED : COLOR(38, 48, 96), any ? MENU_RED_LIGHT : -1, -1, any ? BLACK : -1);
  drawPixelText(right - countWidth, rowY, count, scale + 1, WHITE, -1, -1, BLACK);
}

// Menu options with a highlighted bar and animated pixel pointers around the selection.
void drawOptionList(int cx, int y0, int step, const char *const *labels, int count,
                    int selected, int scale)
{
  int bob = (int)(fabs(sin(animT * 6.0)) * 2.0 * scale);
  for (int i = 0; i < count; i++)
  {
    int y = y0 + i * step;
    int w = pixelTextWidth(labels[i], scale);
    if (i == selected)
    {
      int padX = 4 * scale, padY = 2 * scale;
      setfillstyle(SOLID_FILL, MENU_RED_DARK);
      bar(cx - w / 2 - padX, y - padY, cx + w / 2 + padX, y + 7 * scale + padY);
      setcolor(MENU_RED);
      rectangle(cx - w / 2 - padX, y - padY, cx + w / 2 + padX, y + 7 * scale + padY);
      int gap = 3 * scale + bob;
      drawPixelBits(cx - w / 2 - padX - gap - 4 * scale, y, POINTER_RIGHT_SPRITE, 4, 7, scale,
                    MENU_RED, MENU_GOLD, -1, BLACK);
      drawPixelBits(cx + w / 2 + padX + gap, y, POINTER_LEFT_SPRITE, 4, 7, scale,
                    MENU_RED, MENU_GOLD, -1, BLACK);
      drawPixelTextCentered(cx, y, labels[i], scale, WHITE, COLOR(255, 214, 210), COLOR(120, 10, 22), BLACK);
    }
    else
      drawPixelTextCentered(cx, y, labels[i], scale, COLOR(105, 135, 205), MENU_BLUE_LIGHT, -1, BLACK);
  }
}

// Consistent creator watermark for every application screen.
void drawCreatorSignature()
{
  setviewport(0, 0, SCREEN_W - 1, SCREEN_H - 1, 1);
  settextstyle(SANS_SERIF_FONT, HORIZ_DIR, 1);
  setbkcolor(BLACK);
  setcolor(COLOR(125, 145, 185));
  outtextxy(SCREEN_W - 92, SCREEN_H - 17, (char *)"ACKERMAN");
  setcolor(COLOR(205, 35, 45));
  circle(SCREEN_W - 103, SCREEN_H - 12, 4);
  line(SCREEN_W - 107, SCREEN_H - 12, SCREEN_W - 99, SCREEN_H - 12);
  line(SCREEN_W - 103, SCREEN_H - 16, SCREEN_W - 103, SCREEN_H - 8);
  settextstyle(DEFAULT_FONT, HORIZ_DIR, 1);
  setbkcolor(BLACK);
}

// ---------- screens ----------
void drawMainMenuScreen()
{
  MainMenuLayout L = computeMainMenuLayout(SCREEN_W, SCREEN_H);
  const PanelRect &p = L.p;
  drawCabinet(p);
  drawScreenCornerWebs();
  drawArcadePanel(p, COLOR(20, 34, 98), MENU_RED, COLOR(40, 54, 112));

  char value[32];
  drawPixelText(p.l + L.margin, L.hudY, "BEST TIME", L.small, MENU_GOLD, -1, -1, BLACK);
  if (records.bestTime >= 0.0)
    snprintf(value, sizeof(value), "%.2f S", records.bestTime);
  else
    strcpy(value, "--.-- S");
  drawPixelText(p.l + L.margin, L.hudY + 10 * L.small, value, L.small + 1, MENU_RED_LIGHT, -1, -1, BLACK);
  drawRescueBadge(p.r - L.margin, L.hudY, L.small);

  drawHangingSpider(p.cx(), p.t + 2, L.spiderY, L.small > 1 ? L.small : 2);
  drawPixelTextCentered(p.cx(), L.title1Y, TITLE_LINE_1, L.title, MENU_RED, MENU_RED_LIGHT,
                        COLOR(60, 0, 10), BLACK);
  drawPixelTextCentered(p.cx(), L.title2Y, TITLE_LINE_2, L.title, MENU_BLUE, MENU_BLUE_LIGHT,
                        MENU_BLUE_DARK, BLACK);
  drawPixelTextCentered(p.cx(), L.subtitleY, MAIN_MENU_SUBTITLE, L.small, MENU_TEXT, -1, -1, BLACK);
  drawWebStrand(p.cx() - p.w() * 28 / 100, p.cx() + p.w() * 28 / 100, L.strandY, L.small * 3);

  drawOptionList(p.cx(), L.optionY, L.optionStep, MAIN_MENU_LABELS, MENU_ITEM_COUNT,
                 menuSelection, L.option);
  drawPixelTextCentered(p.cx(), L.footerY, MAIN_MENU_FOOTER, L.footer, MENU_MUTED);
}

void drawHowToPlayScreen()
{
  HowToLayout L = computeHowToLayout(SCREEN_W, SCREEN_H);
  const PanelRect &p = L.p;
  drawCabinet(p);
  drawScreenCornerWebs();
  drawArcadePanel(p, COLOR(20, 34, 98), MENU_RED, COLOR(40, 54, 112));

  drawPixelTextCentered(p.cx(), L.headerY, HOW_TO_TITLE, L.header, MENU_RED, MENU_RED_LIGHT,
                        COLOR(60, 0, 10), BLACK);
  int y = L.bodyY, s = L.body;
  for (int i = 0; i < HOW_TO_GOAL_COUNT; i++, y += L.lineStep)
    drawPixelText(L.x0, y, HOW_TO_GOAL[i], s, MENU_TEXT, -1, -1, BLACK);
  y += L.lineStep;
  drawPixelText(L.x0, y, "CONTROLS", s, MENU_BLUE_LIGHT, -1, -1, BLACK);
  y += L.lineStep;
  int half = (HOW_TO_CONTROL_COUNT + 1) / 2;
  for (int i = 0; i < half; i++, y += L.lineStep)
    for (int col = 0; col < 2; col++)
    {
      int controlIndex = i + col * half;
      if (controlIndex >= HOW_TO_CONTROL_COUNT)
        continue;
      const HowToControl &c = HOW_TO_CONTROLS[controlIndex];
      int x = col == 0 ? L.x0 : L.column2X;
      drawPixelText(x, y, c.key, s, MENU_RED_LIGHT, -1, -1, BLACK);
      drawPixelText(x + (HOW_TO_KEY_CHARS + 1) * 6 * s, y, c.action, s, MENU_TEXT, -1, -1, BLACK);
    }
  y += L.lineStep;
  for (int i = 0; i < HOW_TO_TIP_COUNT; i++, y += L.lineStep)
    drawPixelText(L.x0, y, HOW_TO_TIPS[i], s, MENU_BLUE_LIGHT, -1, -1, BLACK);
  drawPixelTextCentered(p.cx(), L.footerY, HOW_TO_FOOTER, L.footer, MENU_MUTED);
}

bool failureScreenVisible()
{
  return appScreen == APP_GAMEPLAY && missionStage == MISSION_FAILED &&
         crashT <= CRASH_BURST_SECONDS - FAILURE_SCREEN_DELAY;
}

void failureReasonText(char *out, size_t capacity)
{
  char reason[64];
  strncpy(reason, failureReason[0] ? failureReason : "MISSION FAILED", sizeof(reason) - 1);
  reason[sizeof(reason) - 1] = 0;
  for (char *c = reason; *c; c++)
    *c = (char)toupper((unsigned char)*c);
  snprintf(out, capacity, "REASON: %s", reason);
}

// Drawn over the finished gameplay frame: CRT scanlines dim the crash scene behind it.
void drawFailureScreen()
{
  setviewport(0, 0, SCREEN_W - 1, SCREEN_H - 1, 1);
  setcolor(BLACK);
  for (int y = 0; y < SCREEN_H; y += 2)
    line(0, y, SCREEN_W - 1, y);
  drawScreenCornerWebs();

  FailureLayout L = computeFailureLayout(SCREEN_W, SCREEN_H);
  const PanelRect &p = L.p;
  drawArcadePanel(p, COLOR(74, 10, 22), MENU_RED, COLOR(52, 40, 96));

  char text[96];
  strcpy(text, "CITY RESCUE");
  drawPixelText(p.l + L.margin, L.hudY, text, L.small, MENU_GOLD, -1, -1, BLACK);
  drawRescueBadge(p.r - L.margin, L.hudY, L.small);

  int shake = crashT > CRASH_BURST_SECONDS - FAILURE_SCREEN_DELAY - 0.3
                  ? (int)(sin(animT * 70.0) * L.title * 0.6)
                  : 0;
  drawPixelTextCentered(p.cx() + shake, L.titleY, FAILURE_TITLE, L.title, MENU_RED, MENU_RED_LIGHT,
                        COLOR(60, 0, 10), BLACK);
  failureReasonText(text, sizeof(text));
  drawPixelTextCentered(p.cx(), L.reasonY, text, L.small, MENU_GOLD, -1, -1, BLACK);
  drawPixelTextCentered(p.cx(), L.detailY, civilianCarried ? FAILURE_CARRIED_TEXT : FAILURE_WAITING_TEXT,
                        L.small, MENU_TEXT, -1, -1, BLACK);

  drawOptionList(p.cx(), L.optionY, L.optionStep, FAILURE_MENU_LABELS, MENU_ITEM_COUNT,
                 failSelection, L.option);
  drawPixelTextCentered(p.cx(), L.footerY, FAILURE_FOOTER, L.footer, MENU_MUTED);
}

bool completeScreenVisible()
{
  return appScreen == APP_GAMEPLAY && missionStage == MISSION_COMPLETE &&
         celebT >= COMPLETE_SCREEN_DELAY;
}

// Fills the four MISSION COMPLETE detail lines from the last genuine completion.
void completionSummaryLines(char lines[4][64])
{
  snprintf(lines[0], 64, "CIVILIANS RESCUED: %d", civilianCarried ? 1 : 0);
  snprintf(lines[1], 64, "TOTAL RESCUES: %d", records.totalRescues);
  if (lastCompletionTime > 0.0)
    snprintf(lines[2], 64, "TIME: %.2f S", lastCompletionTime);
  else
    strcpy(lines[2], "TIME: --.-- S");
  if (records.bestTime > 0.0)
    snprintf(lines[3], 64, "PERSONAL BEST: %.2f S", records.bestTime);
  else
    strcpy(lines[3], "PERSONAL BEST: --.-- S");
}

void completionRecordNote(char *out, size_t capacity)
{
  if (replayCompletionNoRecord)
    snprintf(out, capacity, "REPLAY - NO RECORD CHANGES");
  else if (lastCompletionNewBest && lastPreviousBest < 0.0)
    snprintf(out, capacity, "%s  FIRST RECORD", NEW_RECORD_TEXT);
  else if (lastCompletionNewBest)
    snprintf(out, capacity, "%s  WAS %.2f S", NEW_RECORD_TEXT, lastPreviousBest);
  else if (lastCompletionTime > 0.0 && records.bestTime > 0.0)
    snprintf(out, capacity, "+%.2f S FROM YOUR BEST", lastCompletionTime - records.bestTime);
  else
    out[0] = 0;
}

// Drawn over the finished gameplay frame, like the failure screen.
void drawCompleteScreen()
{
  setviewport(0, 0, SCREEN_W - 1, SCREEN_H - 1, 1);
  setcolor(BLACK);
  for (int y = 0; y < SCREEN_H; y += 2)
    line(0, y, SCREEN_W - 1, y);
  drawScreenCornerWebs();

  CompleteLayout L = computeCompleteLayout(SCREEN_W, SCREEN_H);
  const PanelRect &p = L.p;
  drawArcadePanel(p, COLOR(14, 40, 104), MENU_RED, COLOR(40, 60, 118));

  char text[96];
  strcpy(text, "CITY RESCUE");
  drawPixelText(p.l + L.margin, L.hudY, text, L.small, MENU_GOLD, -1, -1, BLACK);
  drawRescueBadge(p.r - L.margin, L.hudY, L.small);
  if (!recordsSaveOk)
    drawPixelTextCentered(p.cx(), L.hudY, RECORD_SAVE_FAILED_TEXT, L.small, MENU_RED_LIGHT, -1, -1, BLACK);

  int spiderScale = L.small > 1 ? L.small : 2;
  drawHangingSpider(p.l + p.w() / 4, p.t + 2, L.titleY - 13 * spiderScale, spiderScale);
  drawHangingSpider(p.r - p.w() / 4, p.t + 2, L.titleY - 13 * spiderScale, spiderScale);
  drawPixelTextCentered(p.cx(), L.titleY, COMPLETE_TITLE, L.title, MENU_BLUE, MENU_BLUE_LIGHT,
                        MENU_BLUE_DARK, BLACK);

  char lines[4][64];
  completionSummaryLines(lines);
  for (int i = 0; i < 4; i++)
  {
    bool bestLine = i == 3;
    int col = bestLine ? (lastCompletionNewBest ? MENU_GOLD : MENU_BLUE_LIGHT) : MENU_TEXT;
    drawPixelTextCentered(p.cx(), L.infoY + i * L.infoStep, lines[i], L.small, col, -1, -1, BLACK);
  }
  completionRecordNote(text, sizeof(text));
  if (text[0])
  {
    int y = L.infoY + 4 * L.infoStep;
    if (lastCompletionNewBest)
    {
      bool flash = fmod(animT, 0.5) < 0.3;
      int w = pixelTextWidth(text, L.small);
      setfillstyle(SOLID_FILL, MENU_RED_DARK);
      bar(p.cx() - w / 2 - 3 * L.small, y - 2 * L.small, p.cx() + w / 2 + 3 * L.small, y + 9 * L.small);
      setcolor(MENU_GOLD);
      rectangle(p.cx() - w / 2 - 3 * L.small, y - 2 * L.small, p.cx() + w / 2 + 3 * L.small, y + 9 * L.small);
      drawPixelTextCentered(p.cx(), y, text, L.small, flash ? MENU_GOLD : WHITE, -1, -1, BLACK);
    }
    else
      drawPixelTextCentered(p.cx(), y, text, L.small, MENU_MUTED, -1, -1, BLACK);
  }

  drawOptionList(p.cx(), L.optionY, L.optionStep, COMPLETE_MENU_LABELS, COMPLETE_ITEM_COUNT,
                 completeSelection, L.option);
  drawPixelTextCentered(p.cx(), L.footerY, COMPLETE_FOOTER, L.footer, MENU_MUTED);
}

void renderMenuScreen()
{
  setviewport(0, 0, SCREEN_W - 1, SCREEN_H - 1, 1);
  setbkcolor(BLACK);
  cleardevice();
  if (appScreen == APP_HOW_TO_PLAY)
    drawHowToPlayScreen();
  else
    drawMainMenuScreen();
  drawCreatorSignature();
  swapbuffers();
}

// ---------- input (reads keyPressed, then consumes the menu keys) ----------
int wrapMenuSelection(int selection, int direction, int count = MENU_ITEM_COUNT)
{
  return (selection + direction + count) % count;
}

void consumeMenuKeys()
{
  keyPressed[VK_UP] = keyPressed[VK_DOWN] = false;
  keyPressed[VK_RETURN] = keyPressed[VK_ESCAPE] = keyPressed[VK_SPACE] = false;
}

MenuAction readMainMenuInput()
{
  MenuAction action = MENU_ACTION_NONE;
  if (keyPressed[VK_UP])
    menuSelection = wrapMenuSelection(menuSelection, -1);
  if (keyPressed[VK_DOWN])
    menuSelection = wrapMenuSelection(menuSelection, 1);
  if (keyPressed[VK_RETURN])
    action = menuSelection == 0 ? MENU_ACTION_START
             : menuSelection == 1 ? MENU_ACTION_HOW_TO
                                  : MENU_ACTION_EXIT;
  if (keyPressed[VK_ESCAPE])
    action = MENU_ACTION_EXIT;
  consumeMenuKeys();
  return action;
}

MenuAction readHowToInput()
{
  MenuAction action = keyPressed[VK_RETURN] || keyPressed[VK_ESCAPE] ? MENU_ACTION_BACK : MENU_ACTION_NONE;
  consumeMenuKeys();
  return action;
}

MenuAction readFailureInput()
{
  MenuAction action = MENU_ACTION_NONE;
  if (keyPressed[VK_UP])
    failSelection = wrapMenuSelection(failSelection, -1);
  if (keyPressed[VK_DOWN])
    failSelection = wrapMenuSelection(failSelection, 1);
  if (keyPressed[VK_RETURN])
    action = failSelection == 0 ? MENU_ACTION_RETRY
             : failSelection == 1 ? MENU_ACTION_MAIN_MENU
                                  : MENU_ACTION_EXIT;
  if (keyPressed[VK_ESCAPE])
    action = MENU_ACTION_MAIN_MENU;
  consumeMenuKeys();
  return action;
}

MenuAction readCompleteInput()
{
  MenuAction action = MENU_ACTION_NONE;
  if (keyPressed[VK_UP])
    completeSelection = wrapMenuSelection(completeSelection, -1, COMPLETE_ITEM_COUNT);
  if (keyPressed[VK_DOWN])
    completeSelection = wrapMenuSelection(completeSelection, 1, COMPLETE_ITEM_COUNT);
  if (keyPressed[VK_RETURN])
  {
    const MenuAction choices[COMPLETE_ITEM_COUNT] = {MENU_ACTION_NEXT_MISSION, MENU_ACTION_REPLAY,
                                                     MENU_ACTION_MAIN_MENU, MENU_ACTION_EXIT};
    action = choices[completeSelection];
  }
  if (keyPressed[VK_ESCAPE])
    action = MENU_ACTION_MAIN_MENU;
  consumeMenuKeys();
  return action;
}

// Applies a menu choice. Returns true when the application should exit.
bool applyMenuAction(MenuAction action)
{
  switch (action)
  {
  case MENU_ACTION_START: // same path as a fresh launch: tower start + existing intro
    if (missionIdentity <= recordedMissionIdentity)
      missionIdentity = recordedMissionIdentity + 1;
    else if (missionIdentity < 1)
      missionIdentity = 1;
    missionCompletionRecorded = false;
    currentRunIsReplay = false;
    resetMission();
    failSelection = 0;
    appScreen = APP_GAMEPLAY;
    break;
  case MENU_ACTION_HOW_TO:
    appScreen = APP_HOW_TO_PLAY;
    break;
  case MENU_ACTION_BACK:
    appScreen = APP_MAIN_MENU;
    break;
  case MENU_ACTION_RETRY:  // same level, straight back into the mission (intro skipped)
  case MENU_ACTION_REPLAY: // REPLAY after success restarts mission Identity without counting
    resetMission();
    beginMission();
    currentRunIsReplay = action == MENU_ACTION_REPLAY;
    failSelection = 0;
    completeSelection = 0;
    appScreen = APP_GAMEPLAY;
    break;
  case MENU_ACTION_NEXT_MISSION:
    missionIdentity++;
    missionCompletionRecorded = false;
    currentRunIsReplay = false;
    resetMission();
    completeSelection = 0;
    appScreen = APP_GAMEPLAY;
    break;
  case MENU_ACTION_MAIN_MENU:
    resetMission(); // stops ambience and clears the finished run
    menuSelection = 0;
    failSelection = 0;
    completeSelection = 0;
    appScreen = APP_MAIN_MENU;
    break;
  case MENU_ACTION_EXIT:
    return true;
  default:
    break;
  }
  return false;
}

void drawIntroOverlay()
{
  int cx = VIEW_W / 2;
  int width = VIEW_W < 720 ? VIEW_W - 24 : 690;
  int left = cx - width / 2;
  int top = introT < 2.7 ? VIEW_H / 4 : VIEW_H / 3;
  int bg = introT < 2.7 ? COLOR(12, 24, 48) : COLOR(60, 13, 20);
  setfillstyle(SOLID_FILL, bg);
  bar(left, top, left + width, top + 176);
  setcolor(introT < 2.7 ? COLOR(50, 190, 230) : COLOR(255, 75, 55));
  rectangle(left, top, left + width, top + 176);
  setcolor(WHITE);
  setbkcolor(bg);
  settextstyle(DEFAULT_FONT, HORIZ_DIR, 2);
  if (introT < 2.7)
  {
    outtextxy(cx - 88, top + 28, (char *)"CITY RESCUE");
    settextstyle(SANS_SERIF_FONT, HORIZ_DIR, 1);
    outtextxy(cx - 172, top + 78, (char *)"WEB GUARDIAN: THE CITY NEEDS YOU");
    outtextxy(cx - 124, top + 112, (char *)"A new day over the skyline...");
  }
  else
  {
    setcolor(COLOR(255, 225, 75));
    outtextxy(cx - 120, top + 24, (char *)"EMERGENCY ALERT");
    settextstyle(SANS_SERIF_FONT, HORIZ_DIR, 1);
    setcolor(WHITE);
    outtextxy(cx - 132, top + 78, (char *)"Rescue signal received downtown.");
    outtextxy(cx - 168, top + 108, (char *)"Swing from the tower to the marked rooftop.");
  }
  setcolor(COLOR(210, 215, 230));
  outtextxy(cx - 128, top + 146, (char *)"SPACE / ENTER: skip intro");
  setbkcolor(BLACK);
}

void drawScene()
{
  drawSky();
  drawSkyline();
  drawClouds();
  drawBirds();
  drawGround();
  drawBuildings();
  drawRescueHazards();
  drawTowerCrane();
  drawAnchorStructures();
  // drawWebStrands();
  drawStreetLights();
  drawMarvelBanner();
  drawCars();
  drawPedestrians();
  drawTrafficSignals();
  drawStartGoal();
  drawGhost(); // planned route: above buildings/background, below the character
  drawTrail();
  drawAnchors();
  drawAnchorPreview();
  drawRope();
  drawCharacter();
  drawFx();
  drawCelebration();
  drawCrashBurst();
  drawBanner();
}

// HUD (sidebar and bottom bar).
void hud(int x, int &y, const char *s, int fg = WHITE)
{
  settextstyle(SANS_SERIF_FONT, HORIZ_DIR, 1);
  setbkcolor(PANEL_BG);
  setcolor(fg);
  int charW = textwidth((char *)"M");
  if (charW < 6) charW = 8;
  int maxChars = (SCREEN_W - VIEW_W - 20) / charW;
  if (maxChars < 24) maxChars = 24;

  const char *p = s;
  while (*p)
  {
    size_t remaining = strlen(p);
    size_t take = remaining < (size_t)maxChars ? remaining : (size_t)maxChars;
    if (take < remaining)
    {
      size_t cut = take;
      while (cut > 0 && p[cut] != ' ') cut--;
      if (cut > 0) take = cut;
    }
    char line[160];
    if (take >= sizeof(line)) take = sizeof(line) - 1;
    memcpy(line, p, take);
    line[take] = 0;
    outtextxy(x, y, line);
    y += 18;
    p += take;
    while (*p == ' ') p++;
  }
  setbkcolor(BLACK);
}


void hudWrap(int x, int &y, const char *s, int fg = WHITE)
{
  char ln[40];
  int n = (int)strlen(s), i = 0;
  while (i < n)
  {
    int len = n - i;
    if (len > 34)
      len = 34;
    if (i + len < n)
    {
      int k = len;
      while (k > 0 && s[i + k] != ' ')
        k--;
      if (k > 0)
        len = k;
    }
    memcpy(ln, s + i, len);
    ln[len] = 0;
    hud(x, y, ln, fg);
    i += len;
    while (i < n && s[i] == ' ')
      i++;
  }
}

void legend(int x, int &y, int color, const char *text, int style)
{
  setcolor(color);
  setlinestyle(style, 0, 1);
  line(x, y + 7, x + 26, y + 7);
  line(x, y + 8, x + 26, y + 8);
  setlinestyle(SOLID_LINE, 0, 1);
  int yy = y;
  hud(x + 34, yy, text);
  y += 17;
}

bool visualModeButtonHit(int x, int y)
{
  return x >= SCREEN_W - 43 && x <= SCREEN_W - 7 && y >= 3 && y <= 39;
}

void toggleVisualMode()
{
  visualMode = visualMode == DAY_MODE ? NIGHT_MODE : DAY_MODE;
  strcpy(status, visualMode == NIGHT_MODE ? "Night mode enabled" : "Day mode enabled");
}

void drawVisualModeButton()
{
  int cx = SCREEN_W - 25, cy = 19;
  setfillstyle(SOLID_FILL, COLOR(24, 29, 43));
  bar(cx - 17, cy - 15, cx + 17, cy + 15);
  setcolor(COLOR(105, 121, 151));
  rectangle(cx - 17, cy - 15, cx + 17, cy + 15);
  if (visualMode == DAY_MODE)
  {
    setcolor(COLOR(255, 205, 73));
    setfillstyle(SOLID_FILL, COLOR(255, 208, 84));
    fillellipse(cx, cy - 2, 5, 5);
    for (int i = 0; i < 8; i++)
    {
      double angle = i * PI / 4.0;
      line(cx + (int)(8 * cos(angle)), cy - 2 + (int)(8 * sin(angle)),
           cx + (int)(12 * cos(angle)), cy - 2 + (int)(12 * sin(angle)));
    }
  }
  else
  {
    setfillstyle(SOLID_FILL, COLOR(218, 228, 249));
    fillellipse(cx, cy - 2, 8, 8);
    setfillstyle(SOLID_FILL, COLOR(24, 29, 43));
    fillellipse(cx + 4, cy - 6, 7, 7);
    setcolor(COLOR(135, 161, 205));
    circle(cx, cy - 2, 9);
  }
  setcolor(COLOR(190, 202, 224));
  outtextxy(cx - 3, cy + 8, (char *)"Y");
}

void drawSidebar()
{
  setfillstyle(SOLID_FILL, PANEL_BG);
  bar(VIEW_W, 0, SCREEN_W - 1, VIEW_H - 1);
  setcolor(COLOR(90, 100, 130));
  line(VIEW_W, 0, VIEW_W, VIEW_H - 1);
  drawVisualModeButton();

  const char *names[] = {"STAND", "SWING", "FLIGHT", "CRASHED", "REPLAY"};
  int x = VIEW_W + 8, y = 8;
  char b[96];

  hud(x, y, "CITY RESCUE: WEB GUARDIAN", YELLOW);
  strcpy(b, "C233456 | City Rescue");
  hud(x, y, b);
  y += 4;
  const char *stageName = "Intro";
  if (missionStage == STAGE_1_REACH_CIVILIAN) stageName = "Rescue civilian";
  else if (missionStage == STAGE_2_DELIVER_TO_SAFETY) stageName = "Deliver to safety";
  else if (missionStage == MISSION_COMPLETE) stageName = "Mission complete";
  else if (missionStage == MISSION_FAILED) stageName = "Mission failed";
  sprintf(b, "Objective: %s", stageName);
  hud(x, y, b, missionStage == MISSION_FAILED ? LIGHTRED : YELLOW);
  if (missionIsActive())
  {
    sprintf(b, "Rescue timer: %02d:%02d", (int)(missionTimeRemaining / 60.0),
            (int)missionTimeRemaining % 60);
    hud(x, y, b, missionTimeRemaining < 10.0 ? LIGHTRED : WHITE);
  }
  hud(x, y, "-- STATE --", LIGHTCYAN);
  sprintf(b, "Mode: %s%s%s", names[mode], paused ? " [PAUSED]" : "", slowmo ? " [SLOW]" : "");
  hud(x, y, b);
  double speed = sqrt(body.vx * body.vx + body.vy * body.vy);
  sprintf(b, "Time: %.2f s  Speed: %.1f m/s", elapsed, speed);
  hud(x, y, b);
  if (mode == M_SWING)
    sprintf(b, "Swing: %.1f deg | Rel: %.0f deg", swing.theta * RAD2DEG, releaseAngleDeg);
  else
    sprintf(b, "Swing: -- | Release: %.0f deg", releaseAngleDeg);
  hud(x, y, b);
  if (attachedAnchor >= 0)
  {
    double dx = body.x - anchors[attachedAnchor].x, dy = body.y - anchors[attachedAnchor].y;
    sprintf(b, "Rope length: %.1f m", sqrt(dx * dx + dy * dy));
  }
  else
    sprintf(b, "Rope length: --");
  hud(x, y, b);
  if (attachedAnchor >= 0)
    sprintf(b, "Anchor sel A%d | att A%d", selAnchor + 1, attachedAnchor + 1);
  else
    sprintf(b, "Anchor sel A%d | att --", selAnchor + 1);
  hud(x, y, b);
  sprintf(b, "Collision: %s", collisionMsg);
  hud(x, y, b);
  sprintf(b, "Status: %s", status);
  hudWrap(x, y, b);

  y += 4;
  hud(x, y, "-- OBJECTIVE & SEARCH --", LIGHTCYAN);
  sprintf(b, "Goal: bldg %d roof, x=%.1f m", goalBuilding, goalPoint.x);
  hud(x, y, b);
  hudWrap(x, y, searchMsg);
  if (hasBest)
    sprintf(b, "Planned time: %.2f s", bestTime);
  else
    sprintf(b, "Planned time: --");
  hud(x, y, b);
  if (hasBest)
    sprintf(b, "Planned swings: %d", bestCount);
  else
    sprintf(b, "Planned swings: --");
  hud(x, y, b);
  sprintf(b, "Route: %s", hasBest ? routeText : "--");
  hudWrap(x, y, b);
  sprintf(b, "Route preview: %s [V]", showPaths ? "ON" : "OFF");
  hud(x, y, b);

  y += 4;
  if (missionStage == MISSION_COMPLETE)
  {
    hud(x, y, "-- RESULT --", LIGHTGREEN);
    sprintf(b, "Actual time: %.2f s", elapsed);
    hud(x, y, b);
    if (hasBest)
      sprintf(b, "Planned time: %.2f s", bestTime);
    else
      sprintf(b, "Planned time: -- (manual)");
    hud(x, y, b);
    sprintf(b, "Swings used: %d", swingsUsed);
    hud(x, y, b);
    sprintf(b, "Anchors: %s", runRoute[0] ? runRoute : "--");
    hudWrap(x, y, b);
  }
  else
  {
    hud(x, y, "-- LEGEND --", LIGHTCYAN);
    legend(x, y, COLOR(255, 140, 0), "Actual trail", SOLID_LINE);
    legend(x, y, ROUTE_COL, "Planned route", DOTTED_LINE);
    legend(x, y, LIGHTRED, "Predicted landing", DOTTED_LINE);
    legend(x, y, COLOR(40, 200, 90), "Goal landing strip", SOLID_LINE);
  }
  sprintf(b, "SFX %s | City %s", soundEnabled ? "ON" : "OFF", ambienceEnabled ? "ON" : "OFF");
  hud(x, y, b, COLOR(180, 205, 230));
  sprintf(b, "Auto-release %s [Q] | %s [Y]", autoReleaseAssist ? "ON" : "OFF",
          visualMode == DAY_MODE ? "DAY" : "NIGHT");
  hud(x, y, b, COLOR(180, 205, 230));
  hudWrap(x, y, audioStatus, COLOR(155, 165, 185));
}

void updateMission(double frameTime)
{
  if (!missionIsActive() || paused)
    return;
  double gameTime = frameTime * (slowmo ? 0.25 : 1.0);
  missionTimeRemaining -= gameTime;
  if (missionTimeRemaining <= 0.0)
  {
    missionTimeRemaining = 0.0;
    failMission("TIME EXPIRED");
    return;
  }
}

void updateHint()
{
  if (missionStage == MISSION_INTRO)
    strcpy(hint, "Intro: SPACE or ENTER skips without using the action");
  else if (paused)
    strcpy(hint, "PAUSED: P resumes, N advances 0.05 s");
  else if (missionStage == MISSION_FAILED)
    strcpy(hint, "MISSION FAILED - UP/DOWN + ENTER: retry, main menu or exit | R restarts");
  else if (missionStage == MISSION_COMPLETE)
    strcpy(hint, "MISSION COMPLETE - UP/DOWN + ENTER: next, replay, menu or exit | R restarts");
  else if (missionStage == STAGE_1_REACH_CIVILIAN && mode == M_STAND &&
           landedOn == RESCUE_BUILDING)
    strcpy(hint, "Civilian on this roof: press E to rescue");
  else if (missionStage == STAGE_2_DELIVER_TO_SAFETY &&
           mode == M_STAND && landedOn == RESCUE_BUILDING)
    strcpy(hint, selAnchor == 4
                     ? "A5 route: SPACE clears roof on A4; attach A5 after release"
                     : "Civilian aboard: LEFT/RIGHT anchor, SPACE launch, ENTER extraction route");
  else if (missionStage == STAGE_2_DELIVER_TO_SAFETY && mode == M_STAND &&
           landedOn == EXTRACTION_BUILDING)
    strcpy(hint, "Safe rooftop reached - mission complete");
  else if (mode == M_REPLAY)
  {
    int progress = bestTrace.size() > 1
                       ? (int)(100 * replayTick / (bestTrace.size() - 1))
                       : 0;
    if (attachedAnchor >= 0 && replayStepIndex < (size_t)bestCount)
      sprintf(hint, "REPLAY %d%%: swinging A%d (%d/%d) | X/P returns to manual",
              progress, attachedAnchor + 1, (int)replayStepIndex + 1, bestCount);
    else if (replayStepIndex < (size_t)bestCount)
      sprintf(hint, "REPLAY %d%%: flying to A%d (%d/%d) | X/P stops",
              progress, bestSteps[replayStepIndex].anchor + 1,
              (int)replayStepIndex + 1, bestCount);
    else
      sprintf(hint, "REPLAY %d%%: final flight | X/P stops", progress);
  }
  else if (mode == M_CRASHED)
    strcpy(hint, "CRASHED - PRESS R to reset");
  else if (mode == M_SWING)
    strcpy(hint, civilianCarried
                     ? "Carrying civilian: SPACE releases | LEFT/RIGHT select next anchor"
                     : "Swing manually: SPACE releases | Q toggles optional release assist");
  else if (mode == M_FLIGHT)
    strcpy(hint, civilianCarried
                     ? "Carrying civilian: LEFT/RIGHT anchor, SPACE attaches; land on SAFE ZONE"
                     : "Flying: SPACE attaches to the selected anchor if it is in range");
  else if (hasBest)
    strcpy(hint, "Route preview: V toggles | X replays | SPACE swings manually");
  else
    strcpy(hint, civilianCarried
                     ? "ENTER plans extraction | X replays route | SPACE attaches/releases"
                     : "SPACE attaches | ENTER plans rescue | E rescues civilian");
}

void drawBottomBar()
{
  int bg = COLOR(20, 22, 34);
  setfillstyle(SOLID_FILL, bg);
  bar(0, VIEW_H, SCREEN_W - 1, SCREEN_H - 1);
  setcolor(COLOR(90, 100, 130));
  line(0, VIEW_H, SCREEN_W - 1, VIEW_H);
  setbkcolor(bg);
  settextstyle(SANS_SERIF_FONT, HORIZ_DIR, 1);
  setcolor(WHITE);
  outtextxy(8, VIEW_H + 5, (char *)"SPACE attach/release | E rescue | LEFT/RIGHT anchor | ENTER plan current objective | X replay/stop | R restart");
  outtextxy(8, VIEW_H + 24, (char *)"UP/DOWN release angle | Q auto-release | Y day/night | F maximize/restore | V route | P pause | N step | M slow-mo | S SFX | B ambience | ESC exit");
  setcolor(YELLOW);
  outtextxy(8, VIEW_H + 44, hint);
  setbkcolor(BLACK);
}


void renderFrame()
{
  setviewport(0, 0, SCREEN_W - 1, SCREEN_H - 1, 1);
  setbkcolor(BLACK);
  cleardevice();
  setviewport(0, 0, VIEW_W - 1, VIEW_H - 1, 1); // clip the city drawing to its own area
  drawScene();
  if (missionStage == MISSION_INTRO)
    drawIntroOverlay();
  setviewport(0, 0, SCREEN_W - 1, SCREEN_H - 1, 1);
  drawSidebar();
  drawBottomBar();
  if (failureScreenVisible())
    drawFailureScreen(); // arcade MISSION FAILED menu over the dimmed scene
  else if (completeScreenVisible())
    drawCompleteScreen(); // arcade MISSION COMPLETE menu over the celebration
  drawCreatorSignature();
  swapbuffers();
}

bool searchMissionRoute()
{
  bool extractionStage = missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried;
  if (missionStage != STAGE_1_REACH_CIVILIAN && !extractionStage)
    return false;
  if (mode == M_CRASHED || mode == M_REPLAY)
    return false;

  if (extractionStage)
    setGoalOnBuilding(EXTRACTION_BUILDING, extractionPoint.x);
  else
    setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);

  Body s0 = body;
  Mode startMode = mode;
  int startAnchor = attachedAnchor;
  bool inAir = mode == M_FLIGHT;
  bool isSwinging = mode == M_SWING && attachedAnchor >= 0;
  int from = (inAir || isSwinging) ? attachedAnchor : -1;
  int savedLandedOn = landedOn;
  plannedGoalBuilding = -1;
  plannedWithCivilian = false;
  plannedWithTakeoff = false;
  bool ok = findBestRoute(s0, inAir, from,
                          isSwinging ? &swing : NULL,
                          isSwinging ? swingHalfCycles : 0,
                          isSwinging ? attachedAnchor : -1,
                          extractionStage && rescueTakeoffPending &&
                              mode == M_STAND);
  landedOn = savedLandedOn;
  if (ok)
  {
    plannedStartMode = startMode;
    plannedStartBody = s0;
    plannedStartAnchor = startAnchor;
    plannedGoalBuilding = goalBuilding;
    plannedGoalX = goalPoint.x;
    plannedWithCivilian = civilianCarried;
    plannedWithTakeoff = extractionStage && rescueTakeoffPending &&
                         mode == M_STAND;
  }
  return ok;
}

void showNoRouteStatus(bool extractionStage)
{
  if (extractionStage)
  {
    strcpy(searchMsg, "NO VALID EXTRACTION ROUTE");
    strcpy(status, "NO VALID EXTRACTION ROUTE");
  }
  else
  {
    strcpy(searchMsg, "NO VALID RESCUE ROUTE");
    strcpy(status, "NO VALID RESCUE ROUTE");
  }
}

void pauseForReplayStart()
{
  if (plannedStartMode == M_SWING || plannedStartMode == M_FLIGHT)
    paused = true;
}

// ENTER plans toward the active mission objective, never treats search failure as mission failure.
void runSearch()
{
  bool extractionStage = missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried;
  if (missionStage != STAGE_1_REACH_CIVILIAN && !extractionStage)
  {
    strcpy(status, "Route planning is unavailable outside an active objective");
    return;
  }
  if (mode == M_CRASHED || mode == M_REPLAY)
  {
    strcpy(status, "Cannot plan from the current mode");
    return;
  }
  strcpy(searchMsg, extractionStage ? "Searching extraction route..." : "Searching rescue route...");
  updateHint();
  renderFrame();
  clock_t c0 = clock();
  bool ok = searchMissionRoute();
  double secs = (double)(clock() - c0) / CLOCKS_PER_SEC;
  if (ok)
  {
    showPaths = true; // route becomes visible immediately
    sprintf(searchMsg, "Route found in %.2f s%s", secs, searchAborted ? " (search limit hit)" : "");
    if (bestCount > 0)
    {
      selAnchor = bestSteps[0].anchor;
      releaseAngleDeg = bestSteps[0].angleDeg;
    }
    pauseForReplayStart();
    strcpy(status, paused && (plannedStartMode == M_SWING || plannedStartMode == M_FLIGHT)
                       ? "Route found - paused at start; X replays, P resumes"
                       : "Route found - V toggles, X replays");
  }
  else
    showNoRouteStatus(extractionStage);
}

// Self-tests (run with --self-test).
int selfTestFailures = 0;
void check(const char *name, bool ok)
{
  printf("%-46s %s\n", name, ok ? "PASS" : "FAIL");
  if (!ok)
    selfTestFailures++;
}
// Menu / screen-flow tests. They drive the same input readers and actions the
// main loop uses, by injecting key presses into keyPressed[].
void pressOnly(int key)
{
  for (int i = 0; i < 256; i++)
    keyPressed[i] = false;
  keyPressed[key] = true;
}

bool layoutFitsAt(int W, int H)
{
  MainMenuLayout m = computeMainMenuLayout(W, H);
  bool mainOk = pixelTextWidth(TITLE_LINE_1, m.title) <= m.p.w() &&
                pixelTextWidth(TITLE_LINE_2, m.title) <= m.p.w() &&
                pixelTextWidth(MAIN_MENU_FOOTER, m.footer) <= m.p.w() &&
                m.title >= 2 &&
                m.spiderY + 9 * m.small + 3 * m.small < m.title1Y &&
                m.strandY + 3 * m.small < m.optionY - 2 * m.option &&
                m.optionStep > 7 * m.option + 4 * m.option &&
                m.optionY + (MENU_ITEM_COUNT - 1) * m.optionStep + 9 * m.option < m.footerY &&
                m.footerY + 7 * m.footer < m.p.b;
  HowToLayout h = computeHowToLayout(W, H);
  const int lines = HOW_TO_GOAL_COUNT + 2 + (HOW_TO_CONTROL_COUNT + 1) / 2 + 1 + HOW_TO_TIP_COUNT;
  bool howOk = h.x0 >= h.p.l && h.x0 + HOW_TO_LINE_CHARS * 6 * h.body <= h.p.r &&
               h.bodyY + lines * h.lineStep <= h.footerY &&
               pixelTextWidth(HOW_TO_TITLE, h.header) <= h.p.w();
  FailureLayout f = computeFailureLayout(W, H);
  bool failOk = pixelTextWidth(FAILURE_TITLE, f.title) <= f.p.w() &&
                pixelTextWidth(FAILURE_CARRIED_TEXT, f.small) <= f.p.w() &&
                pixelTextWidth(FAILURE_FOOTER, f.footer) <= f.p.w() &&
                f.detailY + 7 * f.small < f.optionY - 2 * f.option &&
                f.optionY + (MENU_ITEM_COUNT - 1) * f.optionStep + 9 * f.option < f.footerY;
  CompleteLayout c = computeCompleteLayout(W, H);
  bool completeOk = pixelTextWidth(COMPLETE_TITLE, c.title) <= c.p.w() &&
                    pixelTextWidth("NEW PERSONAL BEST!  WAS 999.99 S", c.small) <= c.p.w() &&
                    pixelTextWidth(RECORD_SAVE_FAILED_TEXT, c.small) <= c.p.w() &&
                    pixelTextWidth(COMPLETE_FOOTER, c.footer) <= c.p.w() &&
                    c.hudY + 10 * c.small + 6 * (c.small + 1) < c.titleY - 2 * c.small &&
                    c.infoY + 4 * c.infoStep + 9 * c.small < c.optionY - 2 * c.option &&
                    c.optionStep > 11 * c.option &&
                    c.optionY + (COMPLETE_ITEM_COUNT - 1) * c.optionStep + 9 * c.option < c.footerY &&
                    c.footerY + 7 * c.footer < c.p.b;
  return mainOk && howOk && failOk && completeOk;
}

void selfTestMenus()
{
  AppScreen savedScreen = appScreen;
  int savedMenuSelection = menuSelection, savedFailSelection = failSelection;
  int savedMissionIdentity = missionIdentity, savedRecordedMissionIdentity = recordedMissionIdentity;
  bool savedMissionCompletionRecorded = missionCompletionRecorded;
  bool savedCurrentRunIsReplay = currentRunIsReplay;
  bool savedReplayCompletionNoRecord = replayCompletionNoRecord;
  GameRecords savedRecords = records;
  char savedRecordsPath[sizeof(recordsPath)];
  strcpy(savedRecordsPath, recordsPath);
  recordsPath[0] = 0; // menu tests never touch a records file
  bool savedSound = soundEnabled;
  bool savedKeys[256];
  memcpy(savedKeys, keyPressed, sizeof(savedKeys));
  soundEnabled = false;

  check("application launches on the main menu", appScreen == APP_MAIN_MENU && menuSelection == 0);
  char joinedTitle[64];
  snprintf(joinedTitle, sizeof(joinedTitle), "%s %s", TITLE_LINE_1, TITLE_LINE_2);
  check("menu title is the full CITY RESCUE: WEB GUARDIAN",
        strcmp(GAME_TITLE, "CITY RESCUE: WEB GUARDIAN") == 0 && strcmp(joinedTitle, GAME_TITLE) == 0);

  const char *const reasons[] = {"WORLD BOUNDARY", "BUILDING COLLISION", "CRASH (swing/rope)",
                                 "GROUND IMPACT", "UNSAFE LANDING", "TIME EXPIRED"};
  bool glyphsOk = pixelTextSupported(GAME_TITLE) && pixelTextSupported(MAIN_MENU_SUBTITLE) &&
                  pixelTextSupported(MAIN_MENU_FOOTER) && pixelTextSupported(HOW_TO_TITLE) &&
                  pixelTextSupported(HOW_TO_FOOTER) && pixelTextSupported(FAILURE_TITLE) &&
                  pixelTextSupported(FAILURE_FOOTER) && pixelTextSupported(FAILURE_CARRIED_TEXT) &&
                  pixelTextSupported(FAILURE_WAITING_TEXT) && pixelTextSupported("CONTROLS") &&
                  pixelTextSupported("BEST TIME --.-- S 0123456789") &&
                  pixelTextSupported("RESCUES LEVEL 2") && pixelTextSupported(COMPLETE_TITLE) &&
                  pixelTextSupported(COMPLETE_FOOTER) && pixelTextSupported(RECORD_SAVE_FAILED_TEXT) &&
                  pixelTextSupported("NEW PERSONAL BEST!  WAS 12.34 S  FIRST RECORD +0.56 S FROM YOUR BEST") &&
                  pixelTextSupported("CIVILIANS RESCUED: 1 TOTAL RESCUES: 99 TIME: 1.00 S PERSONAL BEST: --.-- S");
  for (int i = 0; i < COMPLETE_ITEM_COUNT; i++)
    glyphsOk = glyphsOk && pixelTextSupported(COMPLETE_MENU_LABELS[i]);
  for (int i = 0; i < MENU_ITEM_COUNT; i++)
    glyphsOk = glyphsOk && pixelTextSupported(MAIN_MENU_LABELS[i]) &&
               pixelTextSupported(FAILURE_MENU_LABELS[i]);
  for (int i = 0; i < HOW_TO_CONTROL_COUNT; i++)
    glyphsOk = glyphsOk && pixelTextSupported(HOW_TO_CONTROLS[i].key) &&
               pixelTextSupported(HOW_TO_CONTROLS[i].action);
  for (int i = 0; i < HOW_TO_GOAL_COUNT; i++)
    glyphsOk = glyphsOk && pixelTextSupported(HOW_TO_GOAL[i]);
  for (int i = 0; i < HOW_TO_TIP_COUNT; i++)
    glyphsOk = glyphsOk && pixelTextSupported(HOW_TO_TIPS[i]);
  char reasonText[96];
  for (int i = 0; i < 6; i++)
  {
    strcpy(failureReason, reasons[i]);
    failureReasonText(reasonText, sizeof(reasonText));
    glyphsOk = glyphsOk && pixelTextSupported(reasonText);
  }
  failureReason[0] = 0;
  check("pixel font covers every menu string", glyphsOk);

  bool layoutsOk = layoutFitsAt(640, 480) && layoutFitsAt(1024, 640) && layoutFitsAt(1280, 720) &&
                   layoutFitsAt(1366, 645) && layoutFitsAt(1690, 907) && layoutFitsAt(1920, 1030) &&
                   layoutFitsAt(2560, 1400);
  check("all four screen layouts fit from 640x480 to 2560x1400", layoutsOk);

  const char *const requiredKeys[] = {"SPACE", "LEFT/RIGHT", "UP/DOWN", "E", "ENTER", "X", "V", "Q", "P",
                                      "N", "M", "R", "Y", "F", "S", "B", "ESC"};
  bool controlsListed = true, controlsFit = true;
  for (int k = 0; k < 17; k++)
  {
    bool found = false;
    for (int i = 0; i < HOW_TO_CONTROL_COUNT; i++)
      found = found || strcmp(HOW_TO_CONTROLS[i].key, requiredKeys[k]) == 0;
    controlsListed = controlsListed && found;
  }
  for (int i = 0; i < HOW_TO_CONTROL_COUNT; i++)
    controlsFit = controlsFit && (int)strlen(HOW_TO_CONTROLS[i].key) <= HOW_TO_KEY_CHARS &&
                  (int)strlen(HOW_TO_CONTROLS[i].action) <= HOW_TO_ACTION_CHARS;
  for (int i = 0; i < HOW_TO_GOAL_COUNT; i++)
    controlsFit = controlsFit && (int)strlen(HOW_TO_GOAL[i]) <= HOW_TO_LINE_CHARS;
  for (int i = 0; i < HOW_TO_TIP_COUNT; i++)
    controlsFit = controlsFit && (int)strlen(HOW_TO_TIPS[i]) <= HOW_TO_LINE_CHARS;
  check("how-to lists every gameplay key and fits its columns", controlsListed && controlsFit);

  // Navigation wraps and does not touch gameplay state.
  resetMission();
  double angleBefore = releaseAngleDeg;
  int anchorBefore = selAnchor;
  Mode modeBefore = mode;
  appScreen = APP_MAIN_MENU;
  menuSelection = 0;
  pressOnly(VK_UP);
  MenuAction a1 = readMainMenuInput();
  bool upWrapped = menuSelection == 2 && a1 == MENU_ACTION_NONE;
  pressOnly(VK_DOWN);
  readMainMenuInput();
  pressOnly(VK_DOWN);
  readMainMenuInput();
  check("menu UP/DOWN navigate and wrap", upWrapped && menuSelection == 1);
  pressOnly(VK_RETURN);
  MenuAction enterAction = readMainMenuInput();
  check("menu keys never reach gameplay controls",
        releaseAngleDeg == angleBefore && selAnchor == anchorBefore && mode == modeBefore &&
            !hasBest && missionStage == MISSION_INTRO &&
            !keyPressed[VK_RETURN] && !keyPressed[VK_UP] && !keyPressed[VK_DOWN]);

  // HOW TO PLAY and back.
  applyMenuAction(enterAction);
  bool onHowTo = enterAction == MENU_ACTION_HOW_TO && appScreen == APP_HOW_TO_PLAY;
  pressOnly(VK_ESCAPE);
  applyMenuAction(readHowToInput());
  bool escBack = appScreen == APP_MAIN_MENU;
  menuSelection = 1;
  pressOnly(VK_RETURN);
  applyMenuAction(readMainMenuInput());
  pressOnly(VK_RETURN);
  applyMenuAction(readHowToInput());
  check("HOW TO PLAY opens and ESC/ENTER return to menu",
        onHowTo && escBack && appScreen == APP_MAIN_MENU);

  // EXIT from the menu (selection and ESC).
  menuSelection = 2;
  pressOnly(VK_RETURN);
  MenuAction exitChoice = readMainMenuInput();
  bool exitByChoice = exitChoice == MENU_ACTION_EXIT && applyMenuAction(exitChoice);
  menuSelection = 0;
  pressOnly(VK_ESCAPE);
  check("EXIT GAME and ESC request application exit",
        exitByChoice && readMainMenuInput() == MENU_ACTION_EXIT && appScreen == APP_MAIN_MENU);

  // START GAME enters the existing gameplay at its normal start.
  menuSelection = 0;
  pressOnly(VK_RETURN);
  bool startQuit = applyMenuAction(readMainMenuInput());
  check("START GAME opens gameplay at the tower intro",
        !startQuit && appScreen == APP_GAMEPLAY && missionStage == MISSION_INTRO &&
            mode == M_SWING && attachedAnchor == 0 &&
            fabs(body.x - startPoint.x) < 1e-9 && fabs(body.y - startPoint.y) < 1e-9 &&
            fabs(missionTimeRemaining - MISSION_DURATION) < 1e-9 && !failureScreenVisible());

  // Failure screen appears only after a real failure and the crash burst.
  beginMission();
  mode = M_FLIGHT;
  body = Body{40, 20, 0, -4};
  landedOn = -1;
  resolveFlightContact(C_LAND); // ground impact -> real mission failure
  bool hiddenDuringBurst = missionStage == MISSION_FAILED && !failureScreenVisible();
  crashT = CRASH_BURST_SECONDS - FAILURE_SCREEN_DELAY;
  bool shownAfterDelay = failureScreenVisible();
  crashT = 0.0;
  char shownReason[96];
  failureReasonText(shownReason, sizeof(shownReason));
  check("MISSION FAILED screen follows a real failure with its reason",
        hiddenDuringBurst && shownAfterDelay && failureScreenVisible() &&
            strcmp(shownReason, "REASON: GROUND IMPACT") == 0);
  MissionStage stageBefore = missionStage;
  angleBefore = releaseAngleDeg;
  failSelection = 0;
  pressOnly(VK_DOWN);
  readFailureInput();
  pressOnly(VK_UP);
  readFailureInput();
  pressOnly(VK_UP);
  readFailureInput();
  check("failure menu navigates without gameplay side effects",
        failSelection == 2 && missionStage == stageBefore && releaseAngleDeg == angleBefore &&
            !hasBest && mode == M_CRASHED);

  // RETRY MISSION restarts the same level straight into stage 1.
  failSelection = 0;
  failureAudioPending = true;
  pressOnly(VK_RETURN);
  bool retryQuit = applyMenuAction(readFailureInput());
  check("RETRY MISSION restarts the mission from the tower",
        !retryQuit && appScreen == APP_GAMEPLAY && missionStage == STAGE_1_REACH_CIVILIAN &&
            mode == M_SWING && attachedAnchor == 0 && !civilianCarried &&
            fabs(missionTimeRemaining - MISSION_DURATION) < 1e-9 && crashT == 0.0 &&
            !failureAudioPending && failureReason[0] == 0 &&
            !failureScreenVisible());

  // MAIN MENU returns to the start screen and stops the mission.
  mode = M_FLIGHT;
  body = Body{40, 20, 0, -4};
  landedOn = -1;
  resolveFlightContact(C_LAND);
  crashT = 0.0;
  failSelection = 1;
  pressOnly(VK_RETURN);
  applyMenuAction(readFailureInput());
  bool backToMenu = appScreen == APP_MAIN_MENU && missionStage == MISSION_INTRO &&
                    !ambienceOpen && menuSelection == 0 && !failureScreenVisible();
  appScreen = APP_GAMEPLAY;
  beginMission();
  mode = M_FLIGHT;
  landedOn = -1;
  resolveFlightContact(C_LAND);
  crashT = 0.0;
  pressOnly(VK_ESCAPE);
  MenuAction escAction = readFailureInput();
  failSelection = 2;
  pressOnly(VK_RETURN);
  MenuAction exitAction = readFailureInput();
  check("MAIN MENU (or ESC) leaves the failure screen; EXIT exits",
        backToMenu && escAction == MENU_ACTION_MAIN_MENU && exitAction == MENU_ACTION_EXIT &&
            applyMenuAction(exitAction));

  // Completed missions feed the menu's best time and hearts.
  resetMission();
  beginMission();
  rescueTakeoffPending = false;
  civilianCarried = true;
  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  setGoalOnBuilding(EXTRACTION_BUILDING, extractionPoint.x);
  body = Body{goalPoint.x, goalPoint.y + BODY_R, 0, 0};
  landedOn = EXTRACTION_BUILDING;
  mode = M_FLIGHT;
  elapsed = 12.5;
  records.totalRescues = 0;
  records.bestTime = -1.0;
  completeMission();
  check("completed mission updates menu best time and rescues",
        missionStage == MISSION_COMPLETE && records.totalRescues == 1 && fabs(records.bestTime - 12.5) < 1e-9);

  resetMission();
  appScreen = savedScreen;
  menuSelection = savedMenuSelection;
  failSelection = savedFailSelection;
  records = savedRecords;
  strcpy(recordsPath, savedRecordsPath);
  missionIdentity = savedMissionIdentity;
  recordedMissionIdentity = savedRecordedMissionIdentity;
  missionCompletionRecorded = savedMissionCompletionRecorded;
  currentRunIsReplay = savedCurrentRunIsReplay;
  replayCompletionNoRecord = savedReplayCompletionNoRecord;
  soundEnabled = savedSound;
  memcpy(keyPressed, savedKeys, sizeof(savedKeys));
}

// ---------- persistent records + MISSION COMPLETE screen tests ----------
bool readTextFile(const char *path, char *out, size_t capacity)
{
  FILE *file = fopen(path, "r");
  if (file == NULL)
    return false;
  size_t n = fread(out, 1, capacity - 1, file);
  out[n] = 0;
  fclose(file);
  return true;
}

bool writeTextFile(const char *path, const char *text)
{
  FILE *file = fopen(path, "w");
  if (file == NULL)
    return false;
  fputs(text, file);
  return fclose(file) == 0;
}

// Lands a carried civilian on the safe-zone strip through the normal flight-contact path.
void landOnSafeZone(double missionTime)
{
  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  civilianCarried = true;
  rescueTakeoffPending = false;
  setGoalOnBuilding(EXTRACTION_BUILDING, extractionPoint.x);
  mode = M_FLIGHT;
  body = Body{goalPoint.x, goalPoint.y + BODY_R, 0, 0};
  landedOn = EXTRACTION_BUILDING;
  elapsed = missionTime;
  resolveFlightContact(C_LAND);
}

void selfTestRecords()
{
  GameRecords savedRecords = records;
  char savedPath[sizeof(recordsPath)], savedStatus[sizeof(recordsStatus)];
  strcpy(savedPath, recordsPath);
  strcpy(savedStatus, recordsStatus);
  AppScreen savedScreen = appScreen;
  int savedComplete = completeSelection;
  bool savedSound = soundEnabled, savedSaveOk = recordsSaveOk;
  int savedMissionIdentity = missionIdentity;
  int savedRecordedMissionIdentity = recordedMissionIdentity;
  bool savedMissionCompletionRecorded = missionCompletionRecorded;
  bool savedCurrentRunIsReplay = currentRunIsReplay;
  bool savedReplayCompletionNoRecord = replayCompletionNoRecord;
  soundEnabled = false;
  missionIdentity = 1;
  recordedMissionIdentity = 0;
  missionCompletionRecorded = false;
  currentRunIsReplay = false;
  replayCompletionNoRecord = false;

  GameRecords r = {0, -1.0};
  bool first = applyCompletionToRecords(r, 30.5);
  check("records: first completion sets the first personal best",
        first && r.totalRescues == 1 && fabs(r.bestTime - 30.5) < 1e-12);
  bool slower = applyCompletionToRecords(r, 41.0);
  check("records: slower time never replaces the best",
        !slower && r.totalRescues == 2 && fabs(r.bestTime - 30.5) < 1e-12);
  bool faster = applyCompletionToRecords(r, 22.25);
  bool equal = applyCompletionToRecords(r, 22.25);
  check("records: only a strictly faster time is a new best",
        faster && !equal && r.totalRescues == 4 && fabs(r.bestTime - 22.25) < 1e-12);
  bool zero = applyCompletionToRecords(r, 0.0), nan = applyCompletionToRecords(r, std::nan(""));
  check("records: invalid completion times change nothing",
        !zero && !nan && r.totalRescues == 4 && fabs(r.bestTime - 22.25) < 1e-12);

  // Use a throw-away file beside the executable; the real records file is never touched.
  initRecordsPath(); // real path is < MAX_PATH, so ".selftest" always fits in recordsPath
  char testPath[sizeof(recordsPath)], badPath[sizeof(recordsPath) + 8];
  strcpy(testPath, recordsPath[0] ? recordsPath : RECORDS_FILE_NAME);
  strcat(testPath, ".selftest");
  snprintf(badPath, sizeof(badPath), "%s.bad", testPath);
  strcpy(recordsPath, testPath);
  DeleteFileA(testPath);
  DeleteFileA(badPath);

  bool missingOk = loadRecords();
  check("records: missing file is a clean first launch",
        missingOk && records.totalRescues == 0 && records.bestTime < 0.0 && !recordsFileUnreadable);

  records.totalRescues = 7;
  records.bestTime = 19.125;
  bool saved = saveRecords();
  records.totalRescues = 0;
  records.bestTime = -1.0;
  bool loaded = loadRecords();
  char content[512] = "";
  readTextFile(testPath, content, sizeof(content));
  check("records: save then load restores rescues and best time",
        saved && loaded && records.totalRescues == 7 && fabs(records.bestTime - 19.125) < 1e-6 &&
            strncmp(content, "CITY_RESCUE_RECORDS 1", 21) == 0);

  writeTextFile(testPath, "this is not a records file\n");
  bool garbageLoaded = loadRecords();
  bool garbageRejected = !garbageLoaded && recordsFileUnreadable && records.totalRescues == 0 &&
                         records.bestTime < 0.0;
  writeTextFile(testPath, "CITY_RESCUE_RECORDS 1\ntotal_rescues 3\nbest_time -1.000000\n");
  bool inconsistentRejected = !loadRecords() && recordsFileUnreadable;
  writeTextFile(testPath, "CITY_RESCUE_RECORDS 1\ntotal_rescues -2\nbest_time 10.0\n");
  bool negativeRejected = !loadRecords() && recordsFileUnreadable;
  check("records: damaged or inconsistent files are not trusted",
        garbageRejected && inconsistentRejected && negativeRejected);

  writeTextFile(testPath, "garbage that must survive\n");
  loadRecords();
  records.totalRescues = 1;
  records.bestTime = 40.0;
  saveRecords();
  char badContent[128] = "";
  bool badKept = readTextFile(badPath, badContent, sizeof(badContent)) &&
                 strcmp(badContent, "garbage that must survive\n") == 0;
  bool reloaded = loadRecords() && records.totalRescues == 1 && fabs(records.bestTime - 40.0) < 1e-6;
  check("records: unreadable file is kept as .bad before saving", badKept && reloaded);

  // Genuine completions only, via the real completion logic.
  records.totalRescues = 5;
  records.bestTime = 20.0;
  saveRecords();
  resetMission();
  appScreen = APP_GAMEPLAY;
  beginMission();
  rescueCivilian(); // not on the roof: rejected, nothing counted
  bool pickupIgnored = records.totalRescues == 5;
  civilianCarried = true;
  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  body = Body{buildings[1].x + 1.0, buildings[1].y + buildings[1].h + BODY_R, 0, 0};
  landedOn = 1;
  elapsed = 9.0;
  completeMission(); // wrong roof: guard rejects it
  bool wrongRoofIgnored = records.totalRescues == 5 && missionStage == STAGE_2_DELIVER_TO_SAFETY;
  mode = M_FLIGHT;
  resolveFlightContact(C_LAND); // unsafe landing -> failure
  bool failureIgnored = missionStage == MISSION_FAILED && records.totalRescues == 5 &&
                        fabs(records.bestTime - 20.0) < 1e-12;
  check("records: failures, pickups and wrong roofs are not counted",
        pickupIgnored && wrongRoofIgnored && failureIgnored);

  resetMission();
  missionCompletionRecorded = false;
  currentRunIsReplay = false;
  beginMission();
  landOnSafeZone(25.0); // slower than 20.0
  completeMission();     // a second call must not count twice
  GameRecords afterSlow = records;
  loadRecords();
  check("records: slower completion counts the rescue but keeps the saved best",
        missionStage == MISSION_COMPLETE && afterSlow.totalRescues == 6 &&
            fabs(afterSlow.bestTime - 20.0) < 1e-12 && !lastCompletionNewBest &&
            fabs(lastCompletionTime - 25.0) < 1e-12 &&
            records.totalRescues == 6 && fabs(records.bestTime - 20.0) < 1e-6);

  missionIdentity++;
  resetMission();
  missionCompletionRecorded = false;
  currentRunIsReplay = false;
  beginMission();
  landOnSafeZone(15.5);
  GameRecords afterFast = records;
  loadRecords();
  check("records: faster completion saves a new personal best",
        afterFast.totalRescues == 7 && fabs(afterFast.bestTime - 15.5) < 1e-12 &&
            lastCompletionNewBest && fabs(lastPreviousBest - 20.0) < 1e-12 &&
            records.totalRescues == 7 && fabs(records.bestTime - 15.5) < 1e-6);

  DeleteFileA(testPath);
  loadRecords();
  missionIdentity++;
  resetMission();
  missionCompletionRecorded = false;
  currentRunIsReplay = false;
  beginMission();
  landOnSafeZone(33.0);
  char note[96], lines[4][64];
  completionRecordNote(note, sizeof(note));
  completionSummaryLines(lines);
  check("records: first-ever completion is reported as the first record",
        records.totalRescues == 1 && fabs(records.bestTime - 33.0) < 1e-12 && lastCompletionNewBest &&
            lastPreviousBest < 0.0 && strstr(note, "FIRST RECORD") != NULL &&
            strcmp(lines[0], "CIVILIANS RESCUED: 1") == 0 && strcmp(lines[1], "TOTAL RESCUES: 1") == 0 &&
            strcmp(lines[2], "TIME: 33.00 S") == 0 && strcmp(lines[3], "PERSONAL BEST: 33.00 S") == 0);

  // MISSION COMPLETE screen flow.
  celebT = 0.2;
  bool hiddenDuringCelebration = !completeScreenVisible();
  celebT = COMPLETE_SCREEN_DELAY;
  bool shown = completeScreenVisible() && !failureScreenVisible();
  check("MISSION COMPLETE screen follows the celebration", hiddenDuringCelebration && shown);
  double angleBefore = releaseAngleDeg;
  int anchorBefore = selAnchor;
  completeSelection = 0;
  pressOnly(VK_UP);
  readCompleteInput();
  bool wrappedUp = completeSelection == 3;
  pressOnly(VK_DOWN);
  readCompleteInput();
  pressOnly(VK_DOWN);
  readCompleteInput();
  check("complete menu navigates four options without gameplay side effects",
        wrappedUp && completeSelection == 1 && releaseAngleDeg == angleBefore &&
            selAnchor == anchorBefore && missionStage == MISSION_COMPLETE && !hasBest);

  char recordsBeforeReplay[512] = "", recordsAfterReplay[512] = "";
  bool replayRecordsSnapshot = readTextFile(testPath, recordsBeforeReplay, sizeof(recordsBeforeReplay));
  loadCity();
  completeSelection = 1;
  pressOnly(VK_RETURN);
  bool replayQuit = applyMenuAction(readCompleteInput()); // selection 1 = REPLAY
  check("REPLAY restarts the same mission from the tower",
        !replayQuit && appScreen == APP_GAMEPLAY &&
            missionStage == STAGE_1_REACH_CIVILIAN && mode == M_SWING && !civilianCarried &&
            fabs(missionTimeRemaining - MISSION_DURATION) < 1e-9 && records.totalRescues == 1 &&
            currentRunIsReplay && missionCompletionRecorded &&
            recordedMissionIdentity == missionIdentity && !completeScreenVisible());

  int rescuesBeforeReplayWin = records.totalRescues;
  double bestBeforeReplayWin = records.bestTime;
  landOnSafeZone(40.0);
  bool replayWinSaved = loadRecords();
  bool replayWinFileUnchanged =
      readTextFile(testPath, recordsAfterReplay, sizeof(recordsAfterReplay)) &&
      strcmp(recordsBeforeReplay, recordsAfterReplay) == 0;
  bool replayWinNoCount = missionStage == MISSION_COMPLETE &&
                          replayRecordsSnapshot && replayWinSaved && replayWinFileUnchanged &&
                          records.totalRescues == rescuesBeforeReplayWin &&
                          fabs(records.bestTime - bestBeforeReplayWin) < 1e-12 &&
                          replayCompletionNoRecord && !lastCompletionNewBest;
  check("REPLAY win leaves saved rescues and personal best unchanged", replayWinNoCount);

  resetMission();
  beginMission();
  bool replayStateSurvivesInitialization = currentRunIsReplay;
  mode = M_FLIGHT;
  body = Body{40, 20, 0, -4};
  landedOn = -1;
  elapsed = 35.0;
  resolveFlightContact(C_LAND);
  bool replayFailSaved = loadRecords();
  bool replayFailFileUnchanged =
      readTextFile(testPath, recordsAfterReplay, sizeof(recordsAfterReplay)) &&
      strcmp(recordsBeforeReplay, recordsAfterReplay) == 0;
  bool replayFailNoCount = missionStage == MISSION_FAILED &&
                           replayStateSurvivesInitialization && replayFailSaved &&
                           replayFailFileUnchanged &&
                           records.totalRescues == rescuesBeforeReplayWin &&
                           fabs(records.bestTime - bestBeforeReplayWin) < 1e-12;
  check("REPLAY fail leaves saved rescues and personal best unchanged", replayFailNoCount);

  resetMission();
  beginMission();
  missionCompletionRecorded = false;
  currentRunIsReplay = false;
  celebT = COMPLETE_SCREEN_DELAY;
  Building nextMissionBuildings[NUM_BUILDINGS];
  Anchor nextMissionAnchors[NUM_ANCHORS];
  for (int i = 0; i < NUM_BUILDINGS; i++)
    nextMissionBuildings[i] = buildings[i];
  for (int i = 0; i < NUM_ANCHORS; i++)
    nextMissionAnchors[i] = anchors[i];
  Point2 nextMissionCivilian = civilianPoint;
  Point2 nextMissionExtraction = extractionPoint;
  int missionBeforeNext = missionIdentity;
  completeSelection = 0;
  pressOnly(VK_RETURN);
  applyMenuAction(readCompleteInput()); // NEXT MISSION
  bool sameCity = true, sameAnchors = true;
  for (int i = 0; i < NUM_BUILDINGS; i++)
    sameCity = sameCity && buildings[i].x == nextMissionBuildings[i].x &&
               buildings[i].y == nextMissionBuildings[i].y &&
               buildings[i].w == nextMissionBuildings[i].w &&
               buildings[i].h == nextMissionBuildings[i].h;
  for (int i = 0; i < NUM_ANCHORS; i++)
    sameAnchors = sameAnchors && anchors[i].x == nextMissionAnchors[i].x &&
                  anchors[i].y == nextMissionAnchors[i].y;
  bool nextOk = appScreen == APP_GAMEPLAY &&
                missionIdentity == missionBeforeNext + 1 &&
                missionStage == MISSION_INTRO && mode == M_SWING &&
                fabs(civilianPoint.x - nextMissionCivilian.x) < 1e-12 &&
                fabs(civilianPoint.y - nextMissionCivilian.y) < 1e-12 &&
                fabs(extractionPoint.x - nextMissionExtraction.x) < 1e-12 &&
                fabs(extractionPoint.y - nextMissionExtraction.y) < 1e-12 &&
                sameCity && sameAnchors;
  check("NEXT MISSION advances identity without changing city geometry", nextOk);

  beginMission();
  int rescuesBeforeNextWin = records.totalRescues;
  landOnSafeZone(40.0);
  bool nextWinSaved = loadRecords();
  check("NEXT MISSION win counts exactly one new rescue",
        missionStage == MISSION_COMPLETE && nextWinSaved &&
            records.totalRescues == rescuesBeforeNextWin + 1 &&
            fabs(records.bestTime - bestBeforeReplayWin) < 1e-12 &&
            !replayCompletionNoRecord);
  celebT = COMPLETE_SCREEN_DELAY;
  completeSelection = 2;
  pressOnly(VK_RETURN);
  applyMenuAction(readCompleteInput()); // MAIN MENU
  bool menuOk = appScreen == APP_MAIN_MENU && missionStage == MISSION_INTRO && !ambienceOpen;
  appScreen = APP_GAMEPLAY;
  beginMission();
  landOnSafeZone(40.0);
  celebT = COMPLETE_SCREEN_DELAY;
  pressOnly(VK_ESCAPE);
  MenuAction esc = readCompleteInput();
  completeSelection = 3;
  pressOnly(VK_RETURN);
  MenuAction exitChoice = readCompleteInput();
  check("MAIN MENU / ESC / EXIT GAME work from the complete screen",
        menuOk && esc == MENU_ACTION_MAIN_MENU && exitChoice == MENU_ACTION_EXIT &&
            applyMenuAction(exitChoice));

  DeleteFileA(testPath);
  DeleteFileA(badPath);
  resetMission();
  records = savedRecords;
  strcpy(recordsPath, savedPath);
  strcpy(recordsStatus, savedStatus);
  recordsSaveOk = savedSaveOk;
  recordsFileUnreadable = false;
  appScreen = savedScreen;
  missionIdentity = savedMissionIdentity;
  recordedMissionIdentity = savedRecordedMissionIdentity;
  missionCompletionRecorded = savedMissionCompletionRecorded;
  currentRunIsReplay = savedCurrentRunIsReplay;
  replayCompletionNoRecord = savedReplayCompletionNoRecord;
  loadCity();
  completeSelection = savedComplete;
  soundEnabled = savedSound;
  for (int i = 0; i < 256; i++)
    keyPressed[i] = false;
}

void selfTest()
{
  selfTestFailures = 0;
  printf("\n===== SELF TEST =====\n");
  int originalGoalBuilding = goalBuilding, originalLandedOn = landedOn;
  Point2 originalGoalPoint = goalPoint;
  double originalGoalHalf = goalHalf;
  check("world mapping preserves proportions", fabs(SX - SY) < 1e-9);
  check("world bounds fit the city viewport",
        toScreenX(X_MIN) >= 0 && toScreenX(X_MAX) < VIEW_W &&
            toScreenY(Y_MAX) >= 0 && toScreenY(Y_MIN) < VIEW_H);
  check("screen->world->screen round trip",
        toScreenX(screenToWorldX(VIEW_W / 2)) == VIEW_W / 2 &&
            toScreenY(screenToWorldY(VIEW_H / 2)) == VIEW_H / 2);
  int originalScreenW = SCREEN_W, originalScreenH = SCREEN_H;
  int originalViewW = VIEW_W, originalViewH = VIEW_H;
  int originalSideW = SIDE_W, originalBottomH = BOTTOM_H;
  double originalSX = SX, originalSY = SY, originalMapX = MAP_X, originalMapY = MAP_Y;
  configureLayout(1920, 1030);
  bool largeLayoutFits = VIEW_W + SIDE_W == SCREEN_W &&
                         VIEW_H + BOTTOM_H == SCREEN_H &&
                         fabs(SX - SY) < 1e-9 &&
                         toScreenX(X_MAX) < VIEW_W && toScreenY(Y_MIN) < VIEW_H;
  configureLayout(1280, 720);
  bool standardLayoutFits = VIEW_W + SIDE_W == SCREEN_W &&
                            VIEW_H + BOTTOM_H == SCREEN_H &&
                            fabs(SX - SY) < 1e-9 &&
                            toScreenX(X_MAX) < VIEW_W && toScreenY(Y_MIN) < VIEW_H;
  SCREEN_W = originalScreenW;
  SCREEN_H = originalScreenH;
  VIEW_W = originalViewW;
  VIEW_H = originalViewH;
  SIDE_W = originalSideW;
  BOTTOM_H = originalBottomH;
  SX = originalSX;
  SY = originalSY;
  MAP_X = originalMapX;
  MAP_Y = originalMapY;
  check("window layouts consume client area at desktop sizes",
        largeLayoutFits && standardLayoutFits);
  VisualMode originalVisualMode = visualMode;
  MissionStage stageBeforeVisualToggle = missionStage;
  Body bodyBeforeVisualToggle = body;
  char statusBeforeVisualToggle[64];
  strcpy(statusBeforeVisualToggle, status);
  toggleVisualMode();
  bool visualTogglePreservesMission =
      visualMode != originalVisualMode && missionStage == stageBeforeVisualToggle &&
      fabs(body.x - bodyBeforeVisualToggle.x) < 1e-9 &&
      fabs(body.y - bodyBeforeVisualToggle.y) < 1e-9;
  toggleVisualMode();
  check("day/night toggle preserves mission and physics state",
        visualTogglePreservesMission && visualMode == originalVisualMode &&
            visualModeButtonHit(SCREEN_W - 25, 19));
  strcpy(status, statusBeforeVisualToggle);

  Body startBody = {startPoint.x, startPoint.y, 0, 0};
  Swing startSwing;
  bool startAttached = makeSwing(0, startBody, startSwing);
  Body attachedPosition = startBody;
  if (startAttached)
    swingPos(startSwing, attachedPosition);
  check("tower start has valid taut rope", startAttached && startSwing.L >= LMIN && startSwing.L <= LMAX);
  check("tower start matches attached physics state",
        startAttached && fabs(attachedPosition.x - startBody.x) < 1e-9 &&
            fabs(attachedPosition.y - startBody.y) < 1e-9 &&
            fabs(startSwing.omega) < 1e-9);
  check("tower body and rope have initial clearance",
        startAttached && !circleHitsRect(startBody.x, startBody.y, BODY_R, buildings[0]) &&
            ropeClear(0, startBody));
  bool initialArcClear = startAttached;
  Swing clearanceSwing = startSwing;
  Body clearanceBody = startBody;
  for (int i = 0; i < 8 * 120 && initialArcClear; i++)
  {
    swingStep(clearanceSwing, DT);
    swingPos(clearanceSwing, clearanceBody);
    initialArcClear = !swingCrash(clearanceBody, 0);
  }
  check("initial tower swing clears all world geometry", initialArcClear);

  int halfCycles = 0;
  advanceHalfCycleCount(halfCycles, -0.01, 0.01);
  advanceHalfCycleCount(halfCycles, 0.01, 0.02);
  check("half-cycle count persists between simulation steps", halfCycles == 1);
  check("automatic release waits for a completed half-swing",
        !releaseRuleAllows(-0.1, 0.1, 1.0, 0.0, 0) &&
            releaseRuleAllows(-0.1, 0.1, 1.0, 0.0, 1) &&
            !releaseRuleAllows(-0.1, 0.1, -1.0, 0.0, 1));

  Body savedBody = body;
  Swing savedSwing = swing;
  Mode savedMode = mode;
  int savedAnchor = attachedAnchor, savedHalfCycles = swingHalfCycles;
  int savedTrailCounter = trailCounter;
  double savedElapsed = elapsed, savedReleaseAngle = releaseAngleDeg;
  double savedFxT = fxT, savedPredLandX = predLandX, savedCrashT = crashT;
  bool savedSoundEnabled = soundEnabled, savedHasPred = hasPred;
  bool savedAutoReleaseAssist = autoReleaseAssist;
  bool savedSwingAudioPlayed = swingAudioPlayed;
  bool savedFailureAudioPending = failureAudioPending;
  int savedFxKind = fxKind;
  int savedCrashPhrase = crashPhrase;
  Point2 savedFxPos = fxPos, savedCrashPos = crashPos;
  std::vector<Point2> savedTrail = trail, savedPredPath = predPath;
  char savedStatus[64];
  strcpy(savedStatus, status);
  mode = M_SWING;
  body = startBody;
  swing = startSwing;
  attachedAnchor = 0;
  swingHalfCycles = 0;
  releaseAngleDeg = 5.0;
  elapsed = 0.0;
  soundEnabled = false;
  autoReleaseAssist = false;
  swingAudioPlayed = false;
  for (int i = 0; i < 8 * 120 && mode == M_SWING; i++)
    stepPhysics();
  check("manual pendulum stays attached without release assist",
        mode == M_SWING && swingHalfCycles >= 2 && elapsed > 0.0);
  swing.omega = 0.8;
  swingPos(swing, body);
  double releaseVx = body.vx, releaseVy = body.vy;
  releaseWeb();
  check("manual release preserves swing velocity",
        mode == M_FLIGHT && fabs(body.vx - releaseVx) < 1e-9 &&
            fabs(body.vy - releaseVy) < 1e-9);
  body = startBody;
  swing = startSwing;
  swingHalfCycles = 0;
  mode = M_SWING;
  attachedAnchor = 0;
  elapsed = 0.0;
  autoReleaseAssist = true;
  for (int i = 0; i < 8 * 120 && mode == M_SWING; i++)
    stepPhysics();
  check("optional release assist triggers when enabled",
        mode == M_FLIGHT && swingHalfCycles >= 1);
  body = savedBody;
  swing = savedSwing;
  mode = savedMode;
  attachedAnchor = savedAnchor;
  swingHalfCycles = savedHalfCycles;
  trailCounter = savedTrailCounter;
  elapsed = savedElapsed;
  releaseAngleDeg = savedReleaseAngle;
  fxT = savedFxT;
  predLandX = savedPredLandX;
  crashT = savedCrashT;
  hasPred = savedHasPred;
  soundEnabled = savedSoundEnabled;
  autoReleaseAssist = savedAutoReleaseAssist;
  swingAudioPlayed = savedSwingAudioPlayed;
  failureAudioPending = savedFailureAudioPending;
  fxKind = savedFxKind;
  crashPhrase = savedCrashPhrase;
  fxPos = savedFxPos;
  crashPos = savedCrashPos;
  trail = savedTrail;
  predPath = savedPredPath;
  strcpy(status, savedStatus);

  double L = 20.0, Tth = 2 * PI * sqrt(L / G); // pendulum period
  Swing s = {0, 0, L, 5 * DEG2RAD, 0};
  double t = 0, prev = s.theta;
  while (s.theta > 0 && t < 20)
  {
    prev = s.theta;
    swingStep(s, DT);
    t += DT;
  }
  double tq = (t - DT) + DT * prev / (prev - s.theta);
  double Tsim = 4 * tq;
  printf("period: sim %.4f s, theory %.4f s, error %.3f %%\n", Tsim, Tth, 100 * fabs(Tsim - Tth) / Tth);
  check("period error < 1 %", fabs(Tsim - Tth) / Tth < 0.01);

  Swing e = {0, 0, L, 60 * DEG2RAD, 0}; // energy over ~10 periods
  double E0 = -G * L * cos(e.theta), maxErr = 0;
  int n = (int)(10 * Tth / DT);
  for (int i = 0; i < n; i++)
  {
    swingStep(e, DT);
    double err = fabs(swingEnergy(e) - E0) / fabs(E0);
    if (err > maxErr)
      maxErr = err;
  }
  printf("energy: max relative change %.4f %%\n", 100 * maxErr);
  check("energy change < 1 %", maxErr < 0.01);

  Body p = {0, 40, 10, 5}; // projectile to y=0
  double tf = (p.vy + sqrt(p.vy * p.vy + 2 * G * p.y)) / G, xTh = p.vx * tf;
  double px = 0, py = 0;
  while (p.y > 0)
  {
    px = p.x;
    py = p.y;
    flightStep(p, DT);
  }
  double xSim = px + (py / (py - p.y)) * (p.x - px);
  printf("projectile: sim x=%.3f m, theory x=%.3f m, diff %.2f px\n", xSim, xTh, fabs(xSim - xTh) * SX);
  check("landing within 1 pixel", fabs(xSim - xTh) * SX < 1.0);

  Building tb = {10, 0, 10, 10}; // collisions
  check("circle (5,5) r=4.9 misses box", !circleHitsRect(5, 5, 4.9, tb));
  check("circle (5,5) r=5.1 hits box", circleHitsRect(5, 5, 5.1, tb));
  check("segment above box misses", !segmentHitsRect(0, 10.5, 30, 10.5, tb));
  check("segment through box hits", segmentHitsRect(0, 5, 30, 5, tb));
  check("vertical segment through box hits", segmentHitsRect(15, 20, 15, 5, tb));

  std::vector<TracePt> oldTrace = trace, oldBestTrace = bestTrace;
  bool oldHasBest = hasBest, oldAborted = searchAborted;
  double oldBestTime = bestTime;
  int oldBestCount = bestCount;
  long oldNodes = nodes;
  char oldRouteText[128];
  strcpy(oldRouteText, routeText);
  RouteStep oldBestSteps[MAX_SWINGS];
  for (int i = 0; i < MAX_SWINGS; i++)
    oldBestSteps[i] = bestSteps[i];
  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
  bool plannedFromHanging = findBestRoute(startBody, false, 0, &startSwing, 0, 0);
  printf("tower route search: nodes=%ld result=%s\n", nodes, plannedFromHanging ? routeText : "none");
  check("route planner accepts the attached tower start",
        plannedFromHanging && !bestTrace.empty() && bestTrace[0].anchor == 0);
  check("planned tower route ends at the selected goal",
        plannedFromHanging && !bestTrace.empty() &&
            fabs(bestTrace.back().x - goalPoint.x) <= goalHalf &&
            bestTrace.back().y >= goalPoint.y &&
            bestTrace.back().y <= goalPoint.y + BODY_R);
  Mode savedPlannedStartMode = plannedStartMode;
  bool savedReplayPause = paused;
  plannedStartMode = M_SWING;
  paused = false;
  pauseForReplayStart();
  bool swingingPlanPaused = paused;
  plannedStartMode = M_FLIGHT;
  paused = false;
  pauseForReplayStart();
  bool flightPlanPaused = paused;
  plannedStartMode = savedPlannedStartMode;
  paused = savedReplayPause;
  check("swinging and flight plans freeze their replay start",
        swingingPlanPaused && flightPlanPaused);
  Mode replayTestMode = mode, replayTestPlannedMode = plannedStartMode;
  MissionStage replayTestStage = missionStage;
  Body replayTestBody = body, replayTestPlannedBody = plannedStartBody;
  Swing replayTestSwing = swing;
  int replayTestAnchor = attachedAnchor, replayTestPlannedAnchor = plannedStartAnchor;
  int replayTestHalfCycles = swingHalfCycles, replayTestSelAnchor = selAnchor;
  int replayTestGoal = plannedGoalBuilding, replayTestTrailCounter = trailCounter;
  int replayTestLandedOn = landedOn;
  size_t replayTestStepIndex = replayStepIndex, replayTestTick = replayTick;
  bool replayTestPaused = paused, replayTestCarried = civilianCarried;
  bool replayTestTakeoff = rescueTakeoffPending, replayTestHasPred = hasPred;
  bool replayTestPlannedCarried = plannedWithCivilian;
  bool replayTestPlannedTakeoff = plannedWithTakeoff;
  double replayTestGoalX = plannedGoalX, replayTestFxT = fxT;
  double replayTestElapsed = elapsed;
  int replayTestSwingsUsed = swingsUsed;
  bool replayTestSwingAudio = swingAudioPlayed;
  std::vector<Point2> replayTestTrail = trail, replayTestPredPath = predPath;
  char replayTestRunRoute[128], replayTestStatus[64], replayTestSearchMsg[96];
  strcpy(replayTestRunRoute, runRoute);
  strcpy(replayTestStatus, status);
  strcpy(replayTestSearchMsg, searchMsg);
  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  rescueTakeoffPending = false;
  mode = M_SWING;
  body = startBody;
  swing = startSwing;
  attachedAnchor = 0;
  swingHalfCycles = 0;
  elapsed = 0.0;
  plannedStartMode = M_SWING;
  plannedStartBody = startBody;
  plannedStartAnchor = 0;
  plannedGoalBuilding = RESCUE_BUILDING;
  plannedGoalX = goalPoint.x;
  plannedWithCivilian = false;
  plannedWithTakeoff = false;
  paused = false;
  pauseForReplayStart();
  bool swingingStartFrozen = paused;
  startReplay();
  check("X starts replay from the frozen swinging route start",
        swingingStartFrozen && mode == M_REPLAY && !paused &&
            fabs(body.x - startBody.x) < 1e-9 &&
            fabs(body.y - startBody.y) < 1e-9);
  stepPhysics();
  bool replayMovedPhysically = mode == M_REPLAY && replayTick == 1 &&
                               (fabs(body.x - startBody.x) > 1e-9 ||
                                fabs(body.y - startBody.y) > 1e-9);
  check("replay advances through live swing physics", replayMovedPhysically);
  Body replayStopBody = body;
  stopReplay();
  check("stopping replay returns to manual swinging without teleport",
        mode == M_SWING && !paused &&
            fabs(body.x - replayStopBody.x) < 1e-9 &&
            fabs(body.y - replayStopBody.y) < 1e-9 &&
            !hasBest);
  mode = replayTestMode;
  missionStage = replayTestStage;
  body = replayTestBody;
  swing = replayTestSwing;
  attachedAnchor = replayTestAnchor;
  swingHalfCycles = replayTestHalfCycles;
  selAnchor = replayTestSelAnchor;
  plannedStartMode = replayTestPlannedMode;
  plannedStartBody = replayTestPlannedBody;
  plannedStartAnchor = replayTestPlannedAnchor;
  plannedGoalBuilding = replayTestGoal;
  plannedGoalX = replayTestGoalX;
  plannedWithCivilian = replayTestPlannedCarried;
  plannedWithTakeoff = replayTestPlannedTakeoff;
  paused = replayTestPaused;
  civilianCarried = replayTestCarried;
  rescueTakeoffPending = replayTestTakeoff;
  hasPred = replayTestHasPred;
  trailCounter = replayTestTrailCounter;
  replayStepIndex = replayTestStepIndex;
  replayTick = replayTestTick;
  fxT = replayTestFxT;
  elapsed = replayTestElapsed;
  landedOn = replayTestLandedOn;
  swingsUsed = replayTestSwingsUsed;
  swingAudioPlayed = replayTestSwingAudio;
  trail = replayTestTrail;
  predPath = replayTestPredPath;
  strcpy(runRoute, replayTestRunRoute);
  strcpy(status, replayTestStatus);
  strcpy(searchMsg, replayTestSearchMsg);
  trace = oldTrace;
  bestTrace = oldBestTrace;
  hasBest = oldHasBest;
  searchAborted = oldAborted;
  bestTime = oldBestTime;
  bestCount = oldBestCount;
  nodes = oldNodes;
  strcpy(routeText, oldRouteText);
  for (int i = 0; i < MAX_SWINGS; i++)
    bestSteps[i] = oldBestSteps[i];

  // goal landing-zone logic (restores the real goal afterwards)
  setGoalOnBuilding(1, 200.0); // far right of the roof -> must be clamped onto it
  check("goal clamped onto the roof", goalPoint.x >= buildings[1].x && goalPoint.x <= buildings[1].x + buildings[1].w);
  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
  Body lb = {civilianPoint.x, buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + BODY_R, 0, 0};
  landedOn = RESCUE_BUILDING;
  check("goal: landing inside strip accepted", atGoal(lb));
  lb.x = civilianPoint.x + goalHalf + 1.0;
  check("goal: same roof, outside strip rejected", !atGoal(lb));
  lb.x = 108.0;
  landedOn = EXTRACTION_BUILDING;
  check("goal: landing on another roof rejected", !atGoal(lb));
  landedOn = -1;
  check("goal: ground landing rejected", !atGoal(lb));
  goalBuilding = originalGoalBuilding;
  goalPoint = originalGoalPoint;
  goalHalf = originalGoalHalf;
  landedOn = originalLandedOn;

  Mode oldMode = mode;
  MissionStage oldMissionStage = missionStage;
  bool oldCivilianCarried = civilianCarried;
  bool oldRescueTakeoffPending = rescueTakeoffPending;
  bool oldSoundEnabled = soundEnabled, oldPaused = paused, oldSlowmo = slowmo;
  bool oldAmbienceOpen = ambienceOpen;
  Body oldBody = body;
  Swing oldSwing = swing;
  int oldAttachedAnchor = attachedAnchor, oldSelAnchor = selAnchor;
  double oldMissionTime = missionTimeRemaining;
  double oldCrashT = crashT, oldCelebT = celebT;
  double oldElapsed = elapsed, oldFxT = fxT;
  bool oldHasPred = hasPred;
  double oldPredLandX = predLandX;
  int oldTrailCounter = trailCounter;
  size_t oldReplayStepIndex = replayStepIndex, oldReplayTick = replayTick;
  int oldSwingHalfCycles = swingHalfCycles, oldSwingsUsed = swingsUsed;
  double oldReleaseAngle = releaseAngleDeg;
  bool oldEmergencyPlayed = emergencyPlayed;
  double oldIntroT = introT;
  Mode oldPlannedStartMode = plannedStartMode;
  Body oldPlannedStartBody = plannedStartBody;
  int oldPlannedStartAnchor = plannedStartAnchor, oldPlannedGoalBuilding = plannedGoalBuilding;
  double oldPlannedGoalX = plannedGoalX;
  bool oldPlannedWithCivilian = plannedWithCivilian, oldPlannedWithTakeoff = plannedWithTakeoff;
  char oldRunRoute[128], oldSearchMsg[96], oldRouteTextAtMission[128];
  strcpy(oldRunRoute, runRoute);
  strcpy(oldSearchMsg, searchMsg);
  strcpy(oldRouteTextAtMission, routeText);
  bool oldFailureAudioPending = failureAudioPending;
  bool oldFailurePending = failureAudioPending, oldSuccessPending = successAudioPending;
  bool oldSwingAudioPlayed = swingAudioPlayed;
  int oldSuccessAudioStep = successAudioStep, oldCrashPhrase = crashPhrase;
  int missionGoalBuilding = goalBuilding;
  Point2 missionGoalPoint = goalPoint;
  double missionGoalHalf = goalHalf;
  Point2 oldCrashPos = crashPos, oldCelebPos = celebPos;
  char oldStatus[64], oldCollisionMsg[32], oldFailureReason[64];
  strcpy(oldStatus, status);
  strcpy(oldCollisionMsg, collisionMsg);
  strcpy(oldFailureReason, failureReason);
  char oldAudioStatus[64];
  strcpy(oldAudioStatus, audioStatus);
  soundEnabled = false;
  mode = M_FLIGHT;
  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  rescueTakeoffPending = false;
  body = Body{40, 20, 0, -4};
  landedOn = -1;
  resolveFlightContact(C_LAND);
  check("road landing enters terminal failure mode", mode == M_CRASHED && missionStage == MISSION_FAILED);
  double firstCrashT = crashT;
  failMission("duplicate crash");
  check("repeated failure does not restart crash feedback", crashT == firstCrashT);
  mode = M_FLIGHT;
  body = Body{buildings[1].x + 1, buildings[1].y + buildings[1].h + BODY_R, 0, 0};
  landedOn = 1;
  resolveFlightContact(C_LAND);
  check("non-goal rooftop landing is a failure", mode == M_CRASHED && missionStage == MISSION_FAILED);
  mode = M_FLIGHT;
  missionStage = STAGE_1_REACH_CIVILIAN;
  strcpy(lastFlightFailure, "BUILDING COLLISION");
  resolveFlightContact(C_CRASH);
  check("building collision enters terminal failure mode", mode == M_CRASHED);

  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  mode = M_FLIGHT;
  body = Body{civilianPoint.x, buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + BODY_R, 0, 0};
  landedOn = RESCUE_BUILDING;
  resolveFlightContact(C_LAND);
  check("rescue rooftop landing waits for interaction",
        mode == M_STAND && missionStage == STAGE_1_REACH_CIVILIAN);
  body = Body{civilianPoint.x,
              buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + BODY_R, 0, 0};
  mode = M_STAND;
  landedOn = RESCUE_BUILDING;
  Point2 rescuePosition = Point2(body.x, body.y);
  rescueCivilian();
  check("in-range interaction begins carrying the civilian",
        missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianIsCarried() &&
            goalBuilding == EXTRACTION_BUILDING &&
            fabs(goalPoint.x - extractionPoint.x) < 1e-9 &&
            fabs(goalPoint.y - extractionPoint.y) < 1e-9 &&
            fabs(body.x - rescuePosition.x) < 1e-9 &&
            fabs(body.y - rescuePosition.y) < 1e-9);

  selAnchor = 2;
  changeAnchorSelection(1);
  check("anchor selection remains active immediately after rescue", selAnchor == 3);
  tryAttach();
  check("SPACE attachment launches safely from rescue roof",
        mode == M_SWING && attachedAnchor == 3 && civilianCarried &&
            missionStage == STAGE_2_DELIVER_TO_SAFETY &&
            !rescueTakeoffPending);
  bool carriedSwingClear = mode == M_SWING;
  for (int i = 0; i < 20 && mode == M_SWING; i++)
  {
    stepPhysics();
    carriedSwingClear = carriedSwingClear && mode == M_SWING;
  }
  check("manual swing remains controllable while carrying", carriedSwingClear);
  releaseWeb();
  changeAnchorSelection(1);
  check("release preserves carrying and permits in-flight anchor selection",
        mode == M_FLIGHT && civilianCarried && selAnchor == 4);
  tryAttach();
  check("selected anchor can be reattached to while carrying",
        mode == M_SWING && attachedAnchor == 4 && civilianCarried);

  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  civilianCarried = true;
  rescueTakeoffPending = true;
  mode = M_STAND;
  attachedAnchor = -1;
  body = Body{rescuePosition.x,
              buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + BODY_R, 0, 0};
  landedOn = RESCUE_BUILDING;
  clearSearch();
  bool extractionRouteFound = searchMissionRoute();
  printf("stage-2 route search: nodes=%ld aborted=%d route=%s\n",
         nodes, searchAborted ? 1 : 0,
         extractionRouteFound ? routeText : "none");
  check("stage-2 planner targets the safe-zone building",
        goalBuilding == EXTRACTION_BUILDING &&
            fabs(goalPoint.x - extractionPoint.x) < 1e-9 &&
            fabs(goalPoint.y - extractionPoint.y) < 1e-9);
  check("extraction search failure never fails the mission",
        missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried &&
            mode == M_STAND && landedOn == RESCUE_BUILDING);
  if (extractionRouteFound)
  {
    Body plannedOrigin = body;
    startReplay();
    check("stage-2 replay preserves civilian and starts without teleport",
          mode == M_REPLAY && civilianCarried &&
              !paused &&
              fabs(body.x - plannedOrigin.x) < 1e-9 &&
              fabs(body.y - plannedOrigin.y) < 1e-9);
    stepPhysics();
    check("stationary extraction replay physically attaches and moves",
          mode == M_REPLAY && replayTick == 1 &&
              attachedAnchor == bestSteps[0].anchor &&
              (fabs(body.x - plannedOrigin.x) > 1e-9 ||
               fabs(body.y - plannedOrigin.y) > 1e-9));
    Body stoppedSwingBody = body;
    stopReplay();
    check("stopping extraction replay returns to manual swinging",
          mode == M_SWING && !paused && !hasBest &&
              fabs(body.x - stoppedSwingBody.x) < 1e-9 &&
              fabs(body.y - stoppedSwingBody.y) < 1e-9);

    bool swingExtractionFound = searchMissionRoute();
    check("swinging extraction state can be replanned",
          swingExtractionFound &&
              plannedStartMode == M_SWING &&
              plannedGoalBuilding == EXTRACTION_BUILDING);
    if (swingExtractionFound)
    {
      pauseForReplayStart();
      startReplay();
      for (size_t i = 0; i <= bestTrace.size() + 4 && mode == M_REPLAY &&
                          !(attachedAnchor < 0 && replayStepIndex > 0);
           i++)
        stepPhysics();
      bool replayReachedFlight = mode == M_REPLAY &&
                                 attachedAnchor < 0 &&
                                 replayStepIndex > 0;
      check("swinging-start replay executes its release into flight",
            replayReachedFlight);
      if (replayReachedFlight)
      {
        Body stoppedFlightBody = body;
        stopReplay();
        check("stopping flight replay returns to manual flight",
              mode == M_FLIGHT && !paused && !hasBest &&
                  fabs(body.x - stoppedFlightBody.x) < 1e-9 &&
                  fabs(body.y - stoppedFlightBody.y) < 1e-9);
        bool flightExtractionFound = searchMissionRoute();
        check("flying extraction state can be replanned",
              flightExtractionFound &&
                  plannedStartMode == M_FLIGHT &&
                  plannedGoalBuilding == EXTRACTION_BUILDING);
        if (flightExtractionFound)
        {
          int plannedSwings = bestCount;
          int swingsBeforeReplay = swingsUsed;
          Body flightOrigin = body;
          pauseForReplayStart();
          startReplay();
          stepPhysics();
          bool flightReplayMoved = mode == M_REPLAY && replayTick == 1 &&
                                   (fabs(body.x - flightOrigin.x) > 1e-9 ||
                                    fabs(body.y - flightOrigin.y) > 1e-9);
          check("flying-start replay advances through real physics",
                flightReplayMoved);
          for (size_t i = 0; i <= bestTrace.size() + 4 && mode == M_REPLAY; i++)
            stepPhysics();
          check("valid extraction replay completes only on safe-zone landing",
                mode == M_STAND && missionStage == MISSION_COMPLETE &&
                    civilianCarried && landedOn == EXTRACTION_BUILDING &&
                    replayStepIndex == (size_t)plannedSwings &&
                    swingsUsed == swingsBeforeReplay + plannedSwings);
        }
      }
    }
  }
  else
    check("failed extraction search reports no valid route",
          !hasBest && plannedGoalBuilding == -1);

  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  civilianCarried = true;
  rescueTakeoffPending = true;
  missionTimeRemaining = MISSION_DURATION;
  mode = M_STAND;
  attachedAnchor = -1;
  body = Body{rescuePosition.x, rescuePosition.y, 0, 0};
  landedOn = RESCUE_BUILDING;
  selAnchor = 4;
  autoReleaseAssist = false;
  Swing directA5Swing;
  bool directA5WouldHitRescueRoof = false;
  if (makeSwing(selAnchor, body, directA5Swing))
  {
    applyMissionLaunchImpulse(body, directA5Swing, true);
    Body directA5Body = body;
    for (int i = 0; i < 6 * 120; i++)
    {
      swingStep(directA5Swing, DT);
      swingPos(directA5Swing, directA5Body);
      if (swingCrash(directA5Body, selAnchor))
      {
        directA5WouldHitRescueRoof = true;
        break;
      }
    }
  }
  check("direct taut A5 swing from rescue roof collides with the roof",
        directA5WouldHitRescueRoof);
  tryAttach();
  check("A5 request from rescue roof starts the A4 clearance swing",
        mode == M_SWING && attachedAnchor == 3 && selAnchor == 4 &&
            !rescueTakeoffPending &&
            strcmp(status, "Roof clearance on A4 - A5 remains selected") == 0);
  bool manualExtractionReleased = false;
  bool clearedRescueRoofBeforeRelease = false;
  for (int i = 0; i < 6 * 120 && mode == M_SWING; i++)
  {
    double previousTheta = swing.theta;
    stepPhysics();
    if (mode == M_SWING && releaseAngleCrossed(previousTheta, swing.theta, 15.0))
    {
      clearedRescueRoofBeforeRelease =
          body.x > buildings[RESCUE_BUILDING].x + buildings[RESCUE_BUILDING].w &&
          body.y > buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + BODY_R;
      releaseWeb();
      manualExtractionReleased = true;
      break;
    }
  }
  selAnchor = 4;
  bool manualExtractionReattached = false;
  bool a5RopeMatchesClearAirbornePosition = false;
  for (int i = 0; i < 6 * 120 && mode == M_FLIGHT; i++)
  {
    Swing candidate;
    if (makeSwing(selAnchor, body, candidate) && ropeClear(selAnchor, body))
    {
      tryAttach();
      manualExtractionReattached = mode == M_SWING && attachedAnchor == selAnchor;
      if (manualExtractionReattached)
      {
        double actualLength = sqrt(
            (body.x - anchors[selAnchor].x) * (body.x - anchors[selAnchor].x) +
            (anchors[selAnchor].y - body.y) * (anchors[selAnchor].y - body.y));
        a5RopeMatchesClearAirbornePosition =
            body.x > buildings[RESCUE_BUILDING].x + buildings[RESCUE_BUILDING].w &&
            body.y > buildings[RESCUE_BUILDING].y + buildings[RESCUE_BUILDING].h + BODY_R &&
            swing.L >= LMIN && swing.L <= LMAX &&
            fabs(swing.L - actualLength) < 1e-9;
        break;
      }
    }
    if (mode == M_FLIGHT)
      stepPhysics();
  }
  bool secondManualRelease = false;
  for (int i = 0; i < 6 * 120 && mode == M_SWING; i++)
  {
    double previousTheta = swing.theta;
    stepPhysics();
    if (mode == M_SWING && releaseAngleCrossed(previousTheta, swing.theta, 0.0))
    {
      releaseWeb();
      secondManualRelease = true;
      break;
    }
  }
  for (int i = 0; i < 6 * 120 && missionStage == STAGE_2_DELIVER_TO_SAFETY &&
                  mode == M_FLIGHT; i++)
    stepPhysics();
  check("manual A4-to-A5 extraction route reaches the safe zone",
        manualExtractionReleased && manualExtractionReattached &&
            secondManualRelease && missionStage == MISSION_COMPLETE &&
            civilianCarried && landedOn == EXTRACTION_BUILDING &&
            clearedRescueRoofBeforeRelease && a5RopeMatchesClearAirbornePosition);

  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  civilianCarried = true;
  rescueTakeoffPending = false;
  mode = M_FLIGHT;
  body = Body{X_MAX + 2.0, Y_MAX + 2.0, 0, 0};
  landedOn = -2;
  clearSearch();
  bool impossibleExtractionRoute = searchMissionRoute();
  showNoRouteStatus(true);
  check("failed route reports extraction status without ending mission",
        !impossibleExtractionRoute &&
            strcmp(status, "NO VALID EXTRACTION ROUTE") == 0 &&
            missionStage == STAGE_2_DELIVER_TO_SAFETY &&
            civilianCarried && mode == M_FLIGHT);

  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  civilianCarried = true;
  rescueTakeoffPending = false;
  mode = M_STAND;
  body = Body{rescuePosition.x, rescuePosition.y, 0, 0};
  landedOn = RESCUE_BUILDING;
  missionTimeRemaining = oldMissionTime;
  paused = true;
  double pausedTimer = missionTimeRemaining;
  updateMission(0.1);
  check("mission timer pauses while extraction is active",
        missionTimeRemaining == pausedTimer &&
            missionStage == STAGE_2_DELIVER_TO_SAFETY);
  paused = false;
  updateMission(0.02);
  check("extraction remains active after unpausing",
        missionStage == STAGE_2_DELIVER_TO_SAFETY &&
            missionTimeRemaining < pausedTimer);

  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  rescueTakeoffPending = false;
  body.x = civilianPoint.x + RESCUE_INTERACTION_DISTANCE + 1.0;
  rescueCivilian();
  check("out-of-range rescue interaction is rejected",
        missionStage == STAGE_1_REACH_CIVILIAN);
  body.x = civilianPoint.x;
  mode = M_STAND;
  landedOn = RESCUE_BUILDING;
  rescueCivilian();
  check("civilian can be rescued after moving into range",
        missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried);

  mode = M_FLIGHT;
  body = Body{buildings[1].x + 1.0,
              buildings[1].y + buildings[1].h + BODY_R, 0, 0};
  landedOn = 1;
  resolveFlightContact(C_LAND);
  check("non-goal landing during extraction remains a failure",
        mode == M_CRASHED && missionStage == MISSION_FAILED);

  missionStage = STAGE_2_DELIVER_TO_SAFETY;
  civilianCarried = true;
  mode = M_FLIGHT;
  body = Body{goalPoint.x, goalPoint.y + BODY_R, 0, 0};
  landedOn = EXTRACTION_BUILDING;
  resolveFlightContact(C_LAND);
  check("only the designated extraction rooftop completes mission",
        mode == M_STAND && missionStage == MISSION_COMPLETE);

  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  missionTimeRemaining = 0.01;
  paused = false;
  updateMission(0.02);
  check("mission timer expiration triggers failure", missionStage == MISSION_FAILED);

  mode = M_CRASHED;
  missionStage = MISSION_FAILED;
  missionTimeRemaining = 0.0;
  resetMission();
  check("mission restart restores intro, start physics and timer",
        missionStage == MISSION_INTRO && mode == M_SWING &&
            fabs(missionTimeRemaining - MISSION_DURATION) < 1e-9 &&
            !civilianCarried && !rescueTakeoffPending &&
            failureReason[0] == 0 && !hasBest);

  soundEnabled = true;
  char resolvedAudio[MAX_PATH];
  check("audio resolves relative to executable or working directory",
        resolveProjectFile("assets\\audio\\emergency.wav", resolvedAudio, sizeof(resolvedAudio)));
  playEffect("assets\\audio\\missing_test.wav");
  check("missing audio file is reported without failing", strncmp(audioStatus, "Missing audio:", 14) == 0);
  strcpy(audioStatus, oldAudioStatus);
  soundEnabled = oldSoundEnabled;

  bool replayTestAutoRelease = autoReleaseAssist;
  autoReleaseAssist = false;
  missionStage = STAGE_1_REACH_CIVILIAN;
  civilianCarried = false;
  rescueTakeoffPending = false;
  setGoalOnBuilding(RESCUE_BUILDING, civilianPoint.x);
  body = startBody;
  swing = startSwing;
  mode = M_SWING;
  attachedAnchor = 0;
  swingHalfCycles = 0;
  landedOn = -2;
  paused = false;
  clearSearch();
  bool rescueReplayFound = searchMissionRoute();
  size_t rescueReplaySwings = bestCount;
  if (rescueReplayFound)
  {
    pauseForReplayStart();
    startReplay();
    for (size_t i = 0; i <= bestTrace.size() + 4 && mode == M_REPLAY; i++)
      stepPhysics();
  }
  check("rescue replay reaches rooftop through live physics",
        rescueReplayFound && mode == M_STAND &&
            missionStage == STAGE_1_REACH_CIVILIAN &&
            landedOn == RESCUE_BUILDING &&
            fabs(body.x - civilianPoint.x) <= goalHalf &&
            replayStepIndex == rescueReplaySwings);
  autoReleaseAssist = replayTestAutoRelease;

  goalBuilding = missionGoalBuilding;
  goalPoint = missionGoalPoint;
  goalHalf = missionGoalHalf;
  mode = oldMode;
  missionStage = oldMissionStage;
  civilianCarried = oldCivilianCarried;
  rescueTakeoffPending = oldRescueTakeoffPending;
  body = oldBody;
  swing = oldSwing;
  attachedAnchor = oldAttachedAnchor;
  selAnchor = oldSelAnchor;
  missionTimeRemaining = oldMissionTime;
  crashT = oldCrashT;
  celebT = oldCelebT;
  elapsed = oldElapsed;
  fxT = oldFxT;
  hasPred = oldHasPred;
  predLandX = oldPredLandX;
  failureAudioPending = oldFailureAudioPending;
  successAudioPending = oldSuccessPending;
  swingAudioPlayed = oldSwingAudioPlayed;
  successAudioStep = oldSuccessAudioStep;
  crashPhrase = oldCrashPhrase;
  crashPos = oldCrashPos;
  celebPos = oldCelebPos;
  landedOn = originalLandedOn;
  paused = oldPaused;
  slowmo = oldSlowmo;
  failureAudioPending = oldFailurePending;
  hasBest = oldHasBest;
  searchAborted = oldAborted;
  bestTime = oldBestTime;
  bestCount = oldBestCount;
  nodes = oldNodes;
  trace = oldTrace;
  bestTrace = oldBestTrace;
  strcpy(routeText, oldRouteText);
  for (int i = 0; i < MAX_SWINGS; i++)
    bestSteps[i] = oldBestSteps[i];
  trail = savedTrail;
  predPath = savedPredPath;
  trailCounter = oldTrailCounter;
  replayStepIndex = oldReplayStepIndex;
  replayTick = oldReplayTick;
  swingHalfCycles = oldSwingHalfCycles;
  swingsUsed = oldSwingsUsed;
  releaseAngleDeg = oldReleaseAngle;
  emergencyPlayed = oldEmergencyPlayed;
  introT = oldIntroT;
  plannedStartMode = oldPlannedStartMode;
  plannedStartBody = oldPlannedStartBody;
  plannedStartAnchor = oldPlannedStartAnchor;
  plannedGoalBuilding = oldPlannedGoalBuilding;
  plannedGoalX = oldPlannedGoalX;
  plannedWithCivilian = oldPlannedWithCivilian;
  plannedWithTakeoff = oldPlannedWithTakeoff;
  strcpy(runRoute, oldRunRoute);
  strcpy(searchMsg, oldSearchMsg);
  strcpy(routeText, oldRouteTextAtMission);
  strcpy(failureReason, oldFailureReason);
  strcpy(status, oldStatus);
  strcpy(collisionMsg, oldCollisionMsg);
  if (oldAmbienceOpen && ambienceEnabled)
    startAmbience();
  strcpy(audioStatus, oldAudioStatus);
  selfTestMenus();
  selfTestRecords();
  printf("===== END =====\n\n");
}

// Main loop.
int main(int argc, char **argv)
{
  SetProcessDPIAware();
  if (!SystemParametersInfoA(SPI_GETWORKAREA, 0, &monitorWorkArea, 0))
  {
    monitorWorkArea.left = 0;
    monitorWorkArea.top = 0;
    monitorWorkArea.right = GetSystemMetrics(SM_CXSCREEN);
    monitorWorkArea.bottom = GetSystemMetrics(SM_CYSCREEN);
  }
  int maxClientWidth = monitorWorkArea.right - monitorWorkArea.left;
  int maxClientHeight = monitorWorkArea.bottom - monitorWorkArea.top;
  if (maxClientWidth < 640)
    maxClientWidth = GetSystemMetrics(SM_CXSCREEN);
  if (maxClientHeight < 480)
    maxClientHeight = GetSystemMetrics(SM_CYSCREEN);
  int windowedWidth = maxClientWidth * 88 / 100;
  int windowedHeight = maxClientHeight * 84 / 100;
  if (windowedWidth < 900)
    windowedWidth = maxClientWidth;
  if (windowedHeight < 560)
    windowedHeight = maxClientHeight;
  SCREEN_W = windowedWidth;
  SCREEN_H = windowedHeight;

  srand((unsigned)time(NULL));
  loadCity();
  resetMission();
  if (argc > 1 && strcmp(argv[1], "--self-test") == 0)
  {
    soundEnabled = false;
    configureLayout(SCREEN_W, SCREEN_H);
    selfTestFailures = 0;
    selfTest();
    return selfTestFailures == 0 ? 0 : 1;
  }
  initRecordsPath();
  loadRecords();

  int windowId = initwindow(maxClientWidth, maxClientHeight,
                            (char *)"CITY RESCUE: WEB GUARDIAN",
                            monitorWorkArea.left, monitorWorkArea.top, true, false);
  if (windowId < 0)
    return 1;
  gameWindowHandle = findCurrentGameWindow();
  if (gameWindowHandle == NULL)
  {
    closegraph();
    return 1;
  }
  windowedWindowStyle = GetWindowLongPtr(gameWindowHandle, GWL_STYLE);
  windowedExtendedStyle = GetWindowLongPtr(gameWindowHandle, GWL_EXSTYLE);
  RECT initialClientRect = {0, 0, windowedWidth, windowedHeight};
  if (!AdjustWindowRectEx(&initialClientRect, (DWORD)windowedWindowStyle, FALSE,
                          (DWORD)windowedExtendedStyle))
  {
    closegraph();
    return 1;
  }
  int initialOuterWidth = initialClientRect.right - initialClientRect.left;
  int initialOuterHeight = initialClientRect.bottom - initialClientRect.top;
  int initialLeft = monitorWorkArea.left + (maxClientWidth - initialOuterWidth) / 2;
  int initialTop = monitorWorkArea.top + (maxClientHeight - initialOuterHeight) / 2;
  if (!SetWindowPos(gameWindowHandle, NULL, initialLeft, initialTop,
                    initialOuterWidth, initialOuterHeight,
                    SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED | SWP_SHOWWINDOW) ||
      !GetWindowRect(gameWindowHandle, &savedWindowedRect))
  {
    closegraph();
    return 1;
  }
  savedWindowedRectValid = true;
  updateLayout();

  clock_t last = clock();
  double acc = 0.0;
  while (true)
  {
    RECT clientRect;
    int clientWidth = SCREEN_W, clientHeight = SCREEN_H;
    if (GetClientRect(gameWindowHandle, &clientRect))
    {
      clientWidth = clientRect.right - clientRect.left;
      clientHeight = clientRect.bottom - clientRect.top;
    }
    if (clientWidth != SCREEN_W || clientHeight != SCREEN_H)
      configureLayout(clientWidth, clientHeight);
    clock_t now = clock();
    double ft = (double)(now - last) / CLOCKS_PER_SEC;
    last = now;
    if (ft > 0.1)
      ft = 0.1;
    animT += ft;
    if (fxT > 0)
      fxT -= ft;
    if (crashT > 0)
    {
      crashT -= ft;
      if (crashT <= 0 && failureAudioPending)
      {
        playEffect("assets\\audio\\mission_failure.wav");
        failureAudioPending = false;
      }
    }
    if (celebT >= 0)
    {
      celebT += ft;
      if (successAudioPending && successAudioStep == 0 && celebT >= 0.3)
      {
        playEffect("assets\\audio\\rescue.wav");
        successAudioStep = 1;
      }
      if (successAudioPending && celebT >= 0.7)
      {
        playEffect("assets\\audio\\mission_success.wav");
        successAudioPending = false;
      }
    }

    updateKeys();
    // Start menu / how-to screens: only menu keys (plus F for the window) are read,
    // and gameplay code is not reached, so gameplay keys cannot act here.
    if (appScreen != APP_GAMEPLAY)
    {
      if (keyPressed['F'])
        toggleWindowMaximize();
      MenuAction action = appScreen == APP_MAIN_MENU ? readMainMenuInput() : readHowToInput();
      clearmouseclick(WM_LBUTTONDOWN);
      if (applyMenuAction(action))
        break;
      if (appScreen == APP_GAMEPLAY)
      {
        last = clock(); // enter gameplay with a fresh frame clock
        acc = 0.0;
        continue;
      }
      renderMenuScreen();
      delay(8);
      continue;
    }
    if (missionStage == MISSION_INTRO)
    {
      introT += ft;
      if (keyPressed['F'])
        toggleWindowMaximize();
      if (keyPressed['Y'])
        toggleVisualMode();
      if (ismouseclick(WM_LBUTTONDOWN))
      {
        int cx, cy;
        getmouseclick(WM_LBUTTONDOWN, cx, cy);
        if (visualModeButtonHit(cx, cy))
          toggleVisualMode();
      }
      bool skipIntro = keyPressed[VK_SPACE] || keyPressed[VK_RETURN];
      if (keyPressed[VK_ESCAPE])
        break;
      if (skipIntro)
      {
        beginMission();
        keyPressed[VK_SPACE] = false;
        keyPressed[VK_RETURN] = false;
        last = clock();
        acc = 0.0;
      }
      else
      {
        if (introT >= 2.7 && !emergencyPlayed)
        {
          playEffect("assets\\audio\\emergency.wav");
          emergencyPlayed = true;
        }
        if (introT >= 6.0)
          beginMission();
      }
      if (missionStage != MISSION_INTRO)
      {
        updateHint();
        renderFrame();
        delay(8);
        continue;
      }
      updateHint();
      renderFrame();
      delay(8);
      continue;
    }
    // MISSION FAILED / MISSION COMPLETE menus: UP/DOWN/ENTER/ESC drive the menu only.
    // R keeps its existing restart behaviour; F and Y stay window/visual toggles.
    if (failureScreenVisible() || completeScreenVisible())
    {
      bool completeScreen = completeScreenVisible();
      if (keyPressed['F'])
        toggleWindowMaximize();
      if (keyPressed['Y'])
        toggleVisualMode();
      bool restartKey = keyPressed['R'];
      MenuAction action = restartKey ? MENU_ACTION_NONE
                                     : completeScreen ? readCompleteInput()
                                                      : readFailureInput();
      consumeMenuKeys();
      clearmouseclick(WM_LBUTTONDOWN);
      if (restartKey)
      {
        if (completeScreen)
          currentRunIsReplay = true;
        resetMission();
      }
      if (applyMenuAction(action))
        break;
      if (restartKey || action != MENU_ACTION_NONE)
      {
        last = clock();
        acc = 0.0;
      }
      if (appScreen == APP_GAMEPLAY)
      {
        updateHint();
        renderFrame();
      }
      delay(8);
      continue;
    }
    if (keyPressed[VK_ESCAPE])
      break;
    if (keyPressed['R'])
    {
      if (missionStage == MISSION_COMPLETE)
        currentRunIsReplay = true;
      resetMission();
      last = clock();
      acc = 0.0;
    }
    if (keyPressed['S'])
    {
      soundEnabled = !soundEnabled;
      if (!soundEnabled)
        PlaySoundA(NULL, NULL, 0);
      strcpy(audioStatus, soundEnabled ? "Audio effects enabled" : "Audio effects muted");
    }
    if (keyPressed['B'])
    {
      ambienceEnabled = !ambienceEnabled;
      if (ambienceEnabled)
        startAmbience();
      else
      {
        stopAmbience();
        strcpy(audioStatus, "City ambience muted");
      }
    }
    if (keyPressed['P'])
    {
      if (mode == M_REPLAY)
        stopReplay();
      else
        paused = !paused;
    }
    if (keyPressed['M'])
      slowmo = !slowmo;
    if (keyPressed['Q'])
    {
      autoReleaseAssist = !autoReleaseAssist;
      strcpy(status, autoReleaseAssist ? "Optional release assist enabled" : "Manual release only");
    }
    if (keyPressed['Y'])
      toggleVisualMode();
    if (keyPressed['F'])
      toggleWindowMaximize();
    if (keyPressed['V'])
    {
      showPaths = !showPaths;
      if (showPaths && !hasBest && mode == M_STAND)
        strcpy(status, "No planned route yet - press ENTER");
    }
    if (keyPressed['X'])
    {
      if (mode == M_REPLAY)
        stopReplay();
      else if (missionStage == STAGE_1_REACH_CIVILIAN ||
               (missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried))
        startReplay();
      else
        strcpy(status, "No replayable route for the current objective");
    }
    bool stepReq = paused && keyPressed['N'];

    if (missionIsActive() && !paused && keyPressed['E'])
      rescueCivilian();

    if (missionIsActive() && !paused && keyPressed[VK_LEFT])
      changeAnchorSelection(-1);
    if (missionIsActive() && !paused && keyPressed[VK_RIGHT])
      changeAnchorSelection(1);
    if (missionIsActive() && !paused && keyPressed[VK_UP])
    {
      releaseAngleDeg += 5;
      if (releaseAngleDeg > 70)
        releaseAngleDeg = 70;
    }
    if (missionIsActive() && !paused && keyPressed[VK_DOWN])
    {
      releaseAngleDeg -= 5;
      if (releaseAngleDeg < -70)
        releaseAngleDeg = -70;
    }
    if (missionIsActive() && !paused && keyPressed[VK_SPACE])
    {
      if (mode == M_SWING)
        releaseWeb();
      else if (mode == M_STAND || mode == M_FLIGHT)
        tryAttach();
    }

    if (ismouseclick(WM_LBUTTONDOWN))
    {
      int cx, cy;
      getmouseclick(WM_LBUTTONDOWN, cx, cy);
      if (visualModeButtonHit(cx, cy))
        toggleVisualMode();
    }
    else
      clearmouseclick(WM_LBUTTONDOWN);

    if (keyPressed[VK_RETURN] &&
        (missionStage == STAGE_1_REACH_CIVILIAN ||
         (missionStage == STAGE_2_DELIVER_TO_SAFETY && civilianCarried)))
    {
      runSearch();
      last = clock();
      acc = 0;
    }

    double scale = slowmo ? 0.25 : 1.0;
    updateMission(ft);
    if (!paused)
      acc += ft * scale;
    if (stepReq)
      for (int k = 0; k < 6; k++)
        stepPhysics(); // 6 x 1/120 s = 0.05 s
    while (acc >= DT)
    {
      stepPhysics();
      acc -= DT;
    } // fixed time step

    updateHint();
    renderFrame();
    delay(8);
  }
  stopAmbience();
  PlaySoundA(NULL, NULL, 0);
  closegraph();
  return 0;
}

