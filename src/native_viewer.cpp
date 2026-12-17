#include "native_gl.hpp"
#include "paper_sss/detail/computation_control.hpp"
#include <windowsx.h>
#include <commctrl.h>
#include <commdlg.h>
#include <shellapi.h>
#include <atomic>
#include <thread>
#include <mutex>
#include <fstream>
#include <iomanip>
#include <functional>
#include <map>
#include <sstream>
using namespace paper_sss;
using namespace paper_sss::native;
namespace {
constexpr UINT EVENT = WM_APP + 73;
constexpr UINT SNAPSHOT_READY = WM_APP + 74;
enum Id {
    Open = 101,
    AddOff,
    SaveScene,
    Epsilon,
    Budget,
    Seconds,
    Plan,
    Cancel,
    Export,
    Play,
    Restart,
    Focus,
    StartT,
    StartQ,
    GoalT,
    GoalQ,
    Leg,
    Depth,
    Limit,
    ApplyLimit,
    Mode,
    Filter,
    Robot,
    Ghosts,
    Slice,
    SliceValue,
    SplitT,
    SplitR,
    ClassifyT,
    ClassifyR,
    CheckPose,
    SetStart,
    SetGoal,
    ResetCamera,
    Range,
    Axis0,
    Axis1,
    Axis2,
    Opacity,
    Speed,
    Status,
    Filename,
    Canvas,
    AxisLabel0,
    AxisLabel1,
    AxisLabel2,
    DepthLabel,
    LimitLabel,
    OpacityLabel,
    SpeedLabel,
    PredicateView
};
std::wstring wide(const std::string &s) {
    if (s.empty())
        return {};
    int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), nullptr, 0);
    std::wstring out(n, 0);
    MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), out.data(), n);
    return out;
}
std::string utf8(const std::wstring &s) {
    if (s.empty())
        return {};
    int n = WideCharToMultiByte(CP_UTF8, 0, s.data(), int(s.size()), nullptr, 0, nullptr, nullptr);
    std::string out(n, 0);
    WideCharToMultiByte(CP_UTF8, 0, s.data(), int(s.size()), out.data(), n, nullptr, nullptr);
    return out;
}
ExactDecimal D(const char *s) {
    return ExactDecimal::parse(s);
}
std::wstring values(const std::vector<ExactDecimal> &v) {
    std::string out;
    for (const auto &x : v) {
        if (!out.empty())
            out += ", ";
        out += x.str();
    }
    return wide(out);
}
std::wstring values(const Vec3 &v) {
    return values(std::vector<ExactDecimal>(v.begin(), v.end()));
}
std::filesystem::path project_root() {
    wchar_t path[32768]{};
    GetModuleFileNameW(nullptr, path, 32768);
    auto exe = std::filesystem::path(path);
    auto parent = exe.parent_path();
    for (int i = 0; i < 3; ++i)
        parent = parent.parent_path();
    return std::filesystem::exists(parent / L"CMakeLists.txt") ? parent : exe.parent_path();
}
std::filesystem::path dialog(HWND owner, bool save, const wchar_t *filter,
                             const wchar_t *extension = nullptr) {
    wchar_t file[32768]{};
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = file;
    ofn.nMaxFile = 32768;
    ofn.lpstrDefExt = extension;
    auto initial =
        save ? project_root() / L"data" : project_root().parent_path() / L"6DOF_Robot-main/Input";
    auto initial_text = initial.wstring();
    ofn.lpstrInitialDir = initial_text.c_str();
    ofn.Flags = OFN_EXPLORER | OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    if (save ? GetSaveFileNameW(&ofn) : GetOpenFileNameW(&ofn))
        return std::filesystem::path(file);
    return {};
}
struct Event {
    enum Kind { Loaded, Planned, Snapshot, Pose, Box, Failed } kind = Failed;
    std::uint64_t version = 0, selection = 0, pose_version = 0;
    Scene scene;
    std::filesystem::path path;
    std::shared_ptr<const ObstacleGeometry> geometry;
    std::shared_ptr<SSSPlanner> planner;
    TranslationSnapshot snapshot, origin_snapshot;
    std::array<std::vector<DisplayBox>, 4> live_rotation;
    PlanProgress progress;
    ExactPoseCollision pose;
    SoftState box_state = SoftState::Unresolved;
    std::string box_key, reason;
    bool whole = false, origin = false;
};
struct App {
    HWND window = nullptr, canvas = nullptr;
    HFONT font = nullptr;
    std::map<int, HWND> controls;
    Renderer renderer;
    Scene scene;
    bool loaded = false, selftest = false;
    std::filesystem::path filename;
    std::shared_ptr<const ObstacleGeometry> geometry;
    MeshDraw mesh;
    PoseEnclosure start_view, goal_view;
    std::unique_ptr<TemplateTree> research_t;
    TemplateTree research_r;
    TranslationSnapshot research_snapshot, plan_snapshot, research_origin, plan_origin;
    std::unordered_map<NodeId, CellMark> research_origin_states;
    std::wstring active_stage = L"空闲";
    std::mutex slice_mutex;
    std::array<Vec3, 2> live_slice_bounds;
    std::array<std::vector<DisplayBox>, 4> live_rotation;
    std::array<std::vector<DisplayBox>, 4> rotation_boxes;
    std::map<std::pair<std::string, std::string>, CellMark> rotation_states;
    std::map<NodeId, CellMark> translation_states;
    DisplayBox selected_t;
    std::array<Vec3, 2> selected_bounds{};
    NodeId selected_r = 0;
    Vec3 preview_t{};
    std::array<ExactDecimal, 4> preview_q{D("-1"), {}, {}, {}};
    Camera left_camera, right_camera;
    std::array<ViewRect, 5> rects;
    std::thread worker, pose_worker;
    std::atomic_bool busy{false}, cancel_request{false}, pose_busy{false}, pose_cancel{false};
    std::mutex planner_mutex, log_mutex, snapshot_mutex;
    std::unique_ptr<Event> pending_snapshot;
    std::shared_ptr<SSSPlanner> active_planner, last_planner;
    std::ofstream log;
    std::uint64_t version = 0, selection_version = 0, pose_version = 0,
                  requested_pose = ~std::uint64_t(0), revision = 1;
    std::atomic<unsigned> display_depth{8};
    std::atomic<std::size_t> display_limit{200000};
    bool playing = false, dirty = true, dragging = false, moved = false;
    int drag_view = 0, mouse_x = 0, mouse_y = 0;
    double playback = 0;
    std::wstring message = L"正在载入场景…";
    ExactPoseCollision last_pose;
    bool pose_known = false;
    std::chrono::steady_clock::time_point last_tick = std::chrono::steady_clock::now(),
                                          pose_changed = last_tick;
    int smoke_exit = 1;
    bool smoke_done = false;
    std::size_t robot_frames = 0;
    unsigned smoke_rdepth = 0;
    void record(const std::string &s) {
        std::lock_guard<std::mutex> lock(log_mutex);
        if (log) {
            SYSTEMTIME t;
            GetLocalTime(&t);
            log << std::setfill('0') << std::setw(2) << t.wHour << ':' << std::setw(2) << t.wMinute
                << ':' << std::setw(2) << t.wSecond << " " << s << '\n';
            log.flush();
        }
    }
    void post(Event *e) {
        if (e->kind == Event::Snapshot) {
            std::lock_guard<std::mutex> lock(snapshot_mutex);
            bool wake = !pending_snapshot;
            pending_snapshot.reset(e);
            if (wake && !PostMessageW(window, SNAPSHOT_READY, 0, 0))
                pending_snapshot.reset();
            return;
        }
        if (!PostMessageW(window, EVENT, 0, reinterpret_cast<LPARAM>(e)))
            delete e;
    }
    HWND control(int id, const wchar_t *klass, const wchar_t *text, DWORD style = 0) {
        auto h = CreateWindowExW(0, klass, text, WS_CHILD | WS_VISIBLE | style, 0, 0, 10, 10,
                                 window, reinterpret_cast<HMENU>(INT_PTR(id)),
                                 GetModuleHandleW(nullptr), nullptr);
        controls[id] = h;
        SendMessageW(h, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        return h;
    }
    void label(const wchar_t *text, int x, int y, int w, int h = 22) {
        auto hwnd = CreateWindowExW(0, L"STATIC", text, WS_CHILD | WS_VISIBLE, x, y, w, h, window,
                                    nullptr, GetModuleHandleW(nullptr), nullptr);
        SendMessageW(hwnd, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
    }
    void set(int id, const std::wstring &s) {
        SetWindowTextW(controls[id], s.c_str());
    }
    std::wstring get(int id) {
        auto n = GetWindowTextLengthW(controls[id]);
        std::wstring out(std::size_t(n) + 1, 0);
        GetWindowTextW(controls[id], out.data(), n + 1);
        out.resize(n);
        return out;
    }
    bool checked(int id) {
        return SendMessageW(controls[id], BM_GETCHECK, 0, 0) == BST_CHECKED;
    }
    int slider(int id) {
        return int(SendMessageW(controls[id], TBM_GETPOS, 0, 0));
    }
    void touch(bool rebuild = true) {
        if (rebuild)
            ++revision;
        dirty = true;
        if (canvas)
            InvalidateRect(canvas, nullptr, FALSE);
    }
    void set_message(std::wstring s) {
        message = std::move(s);
        refresh_status();
    }
    void enable_form(bool enabled) {
        for (int id : {Open, AddOff, SaveScene, Plan, Epsilon, Budget, Seconds, StartT, StartQ,
                       GoalT, GoalQ, Leg, ClassifyT, ClassifyR})
            EnableWindow(controls[id], enabled);
        EnableWindow(controls[Cancel], !enabled);
    }
    void start_job(std::function<void()> job) {
        if (busy) {
            set_message(L"任务尚在运行，可先取消；旋转预览仍可操作。");
            return;
        }
        if (worker.joinable())
            worker.join();
        cancel_request = false;
        busy = true;
        enable_form(false);
        worker = std::thread([this, job = std::move(job)]() {
            detail::ScopedComputationControl control([this] { return cancel_request.load(); });
            try {
                job();
            } catch (const std::exception &e) {
                auto event = new Event;
                event->kind = Event::Failed;
                event->version = version;
                event->reason = e.what();
                post(event);
            }
        });
    }
    const TemplateTree &rotation_tree() const {
        return last_planner && controls.count(Mode) &&
                       SendMessageW(controls.at(Mode), CB_GETCURSEL, 0, 0) == 1 &&
                       last_planner->tree().rotations().size() > 1
                   ? last_planner->tree().rotations()
                   : research_r;
    }
    void receive_snapshot() {
        std::unique_ptr<Event> e;
        {
            std::lock_guard<std::mutex> lock(snapshot_mutex);
            e = std::move(pending_snapshot);
        }
        if (e)
            event(std::move(e));
    }
    bool show_origin() const {
        return controls.count(PredicateView) &&
               SendMessageW(controls.at(PredicateView), CB_GETCURSEL, 0, 0) == 0;
    }
    static CellMark origin_mark(SoftState state) {
        switch (state) {
        case SoftState::Free:
            return CellMark::Free;
        case SoftState::Stuck:
            return CellMark::Stuck;
        case SoftState::Mixed:
            return CellMark::Mixed;
        default:
            return CellMark::Unknown;
        }
    }
    static TranslationSnapshot origin_snapshot(const TranslationSnapshot &snapshot,
                                               const SSSPlanner &planner) {
        auto out = snapshot;
        for (auto &box : out.boxes)
            box.mark = origin_mark(planner.displayed_origin(box.id));
        return out;
    }
    void refresh_plan_views() {
        if (!last_planner || busy)
            return;
        plan_snapshot = translation_snapshot(last_planner->tree().translations(), display_depth,
                                             display_limit, last_planner.get());
        plan_origin = origin_snapshot(plan_snapshot, *last_planner);
    }
    void paint_origin_rotation() {
        if (!show_origin())
            return;
        const auto &snapshot = current_snapshot();
        auto found =
            std::find_if(snapshot.boxes.begin(), snapshot.boxes.end(), [&](const DisplayBox &box) {
                return box.depth == selected_t.depth && box.lo == selected_t.lo &&
                       box.hi == selected_t.hi;
            });
        const auto mark = found == snapshot.boxes.end() ? CellMark::Unknown : found->mark;
        for (auto &chart : rotation_boxes)
            for (auto &box : chart)
                box.mark = mark;
    }
    void make_research() {
        research_t = std::make_unique<TemplateTree>(*scene.domain);
        std::vector<NodeId> leaves{0};
        for (int depth = 0; depth < 3; ++depth) {
            std::vector<NodeId> next;
            for (auto id : leaves) {
                auto children = research_t->split(id);
                next.insert(next.end(), children.begin(), children.end());
            }
            leaves = std::move(next);
        }
        research_r = TemplateTree();
        auto charts = research_r.split(0);
        for (auto id : charts) {
            auto children = research_r.split(id);
            for (auto child : children)
                research_r.split(child);
        }
        selected_r = charts[0];
        translation_states.clear();
        research_origin_states.clear();
        rotation_states.clear();
        rebuild_research();
    }
    static bool inheritable(CellMark mark) {
        return mark == CellMark::Free || mark == CellMark::Stuck;
    }
    template <class Marks> CellMark research_mark(NodeId id, const Marks &marks) const {
        for (auto current = id; current != no_node; current = research_t->node(current).parent) {
            if (auto found = marks.find(current);
                found != marks.end() && (current == id || inheritable(found->second)))
                return found->second;
        }
        return CellMark::Unknown;
    }
    std::string translation_key() const {
        std::string key;
        for (unsigned level = 0; level < selected_t.depth; ++level)
            key += char('0' + selected_t.translation_child(level));
        return key;
    }
    CellMark research_rotation_mark(NodeId id) {
        auto translation = translation_key();
        const auto rotation = rkey(id);
        for (;;) {
            if (auto found = rotation_states.find({translation, rotation});
                found != rotation_states.end() &&
                (translation.size() == selected_t.depth || inheritable(found->second)))
                return found->second;
            if (translation.empty())
                break;
            translation.pop_back();
        }
        return CellMark::Unknown;
    }
    void rebuild_research() {
        if (!research_t)
            return;
        research_snapshot = translation_snapshot(*research_t, display_depth, display_limit);
        research_origin = research_snapshot;
        for (auto &box : research_snapshot.boxes)
            box.mark = research_mark(box.id, translation_states);
        for (auto &box : research_origin.boxes)
            box.mark = research_mark(box.id, research_origin_states);
        rebuild_rotation();
        touch();
    }
    std::string rkey(NodeId id) {
        std::vector<unsigned> path;
        auto current = id;
        while (rotation_tree().node(current).level) {
            path.push_back(rotation_tree().node(current).child_code);
            current = rotation_tree().node(current).parent;
        }
        std::reverse(path.begin(), path.end());
        std::string out = std::to_string(rotation_tree().node(id).chart);
        for (auto code : path)
            out += "," + std::to_string(code);
        return out;
    }
    std::vector<unsigned> rpath(NodeId id) {
        std::vector<unsigned> out;
        auto current = id;
        while (rotation_tree().node(current).level) {
            out.push_back(rotation_tree().node(current).child_code);
            current = rotation_tree().node(current).parent;
        }
        std::reverse(out.begin(), out.end());
        out.insert(out.begin(), unsigned(rotation_tree().node(id).chart));
        return out;
    }
    void rebuild_rotation() {
        if (busy && !last_planner && SendMessageW(controls[Mode], CB_GETCURSEL, 0, 0) == 1 &&
            active_stage != L"空闲") {
            rotation_boxes = live_rotation;
            paint_origin_rotation();
            touch();
            return;
        }
        if (last_planner && controls.count(Mode) &&
            SendMessageW(controls[Mode], CB_GETCURSEL, 0, 0) == 1) {
            rotation_boxes =
                rotation_slice(*last_planner, selected_bounds, display_depth, display_limit);
            paint_origin_rotation();
            touch();
            return;
        }
        for (auto &v : rotation_boxes)
            v.clear();
        if (rotation_tree().size() < 5)
            return;
        std::vector<NodeId> stack;
        for (auto id : rotation_tree().node(0).children)
            stack.push_back(id);
        std::size_t count = 0;
        while (!stack.empty()) {
            auto id = stack.back();
            stack.pop_back();
            const auto &n = rotation_tree().node(id);
            if (n.leaf() || n.level >= display_depth) {
                if (count++ >= display_limit)
                    continue;
                DisplayBox b;
                b.id = id;
                b.depth = n.level;
                b.chart = n.chart;
                int coordinate = 0;
                for (int k = 0; k < 4; ++k)
                    if (k != n.chart) {
                        b.lo[coordinate] = approximate(n.box.lo[k]);
                        b.hi[coordinate] = approximate(n.box.hi[k]);
                        ++coordinate;
                    }
                b.mark = research_rotation_mark(id);
                rotation_boxes[n.chart].push_back(b);
            } else
                for (auto child : n.children)
                    stack.push_back(child);
        }
        paint_origin_rotation();
        touch();
    }
    const TranslationSnapshot &current_snapshot() {
        bool plan_mode = SendMessageW(controls[Mode], CB_GETCURSEL, 0, 0) == 1;
        if (plan_mode && !plan_snapshot.boxes.empty())
            return show_origin() ? plan_origin : plan_snapshot;
        return show_origin() ? research_origin : research_snapshot;
    }
    void select_t(const DisplayBox &b) {
        selected_t = b;
        selected_bounds = translation_box_from_path(*scene.domain, b);
        {
            std::lock_guard<std::mutex> lock(slice_mutex);
            live_slice_bounds = selected_bounds;
        }
        for (int k = 0; k < 3; ++k)
            preview_t[k] = (selected_bounds[0][k] + selected_bounds[1][k]) * D("0.5");
        ++selection_version;
        rebuild_rotation();
        changed_pose();
        record("selected_R3 Tdepth=" + std::to_string(b.depth) +
               " center=" + utf8(values(preview_t)));
    }
    void changed_pose() {
        ++pose_version;
        pose_known = false;
        pose_changed = std::chrono::steady_clock::now();
        playing = false;
        update_q();
        touch(false);
    }
    void update_q() {
        if (rotation_tree().size() < 5)
            return;
        if (selected_r >= rotation_tree().size() || rotation_tree().node(selected_r).chart < 0)
            selected_r = rotation_tree().node(0).children[0];
        const auto &n = rotation_tree().node(selected_r);
        bool full = SendMessageW(controls[Range], CB_GETCURSEL, 0, 0) == 1;
        int axis = 0;
        for (int k = 0; k < 4; ++k) {
            if (k == n.chart) {
                preview_q[k] = D("-1");
                continue;
            }
            auto lo = full ? D("-1") : n.box.lo[k], hi = full ? D("1") : n.box.hi[k];
            auto fraction = ExactDecimal::parse(std::to_string(slider(Axis0 + axis))) * D("0.001");
            preview_q[k] = lo + (hi - lo) * fraction;
            std::string names = "wxyz";
            set(AxisLabel0 + axis, wide(std::string(1, names[k]) + " in [" + lo.str() + ", " +
                                        hi.str() + "] = " + preview_q[k].str()));
            ++axis;
        }
    }
    void select_r(NodeId id) {
        selected_r = id;
        for (int k = 0; k < 3; ++k)
            SendMessageW(controls[Axis0 + k], TBM_SETPOS, TRUE, 500);
        changed_pose();
        record("selected_SO3 " + rkey(id));
    }
    void fill_form() {
        set(Epsilon, wide(scene.epsilon->str()));
        set(Budget, std::to_wstring(*scene.max_boxes));
        set(Leg, wide(scene.robot_leg->str()));
        set(StartT, values(scene.start->position));
        set(GoalT, values(scene.goal->position));
        set(StartQ, values(scene.start->orientation));
        set(GoalQ, values(scene.goal->orientation));
        start_view = represent_pose(*scene.start, 32);
        goal_view = represent_pose(*scene.goal, 32);
    }
    Scene read_form() {
        Scene next = scene;
        next.epsilon = ExactDecimal::parse(utf8(get(Epsilon)));
        next.max_boxes = ExactDecimal::parse(utf8(get(Budget))).unsigned_integer();
        next.robot_leg = ExactDecimal::parse(utf8(get(Leg)));
        for (auto entry : {std::make_pair(&next.start, std::make_pair(StartT, StartQ)),
                           std::make_pair(&next.goal, std::make_pair(GoalT, GoalQ))}) {
            auto t = parse_components(utf8(get(entry.second.first))),
                 q = parse_components(utf8(get(entry.second.second)));
            if (t.size() != 3 || (q.size() != 3 && q.size() != 4))
                throw std::runtime_error(
                    "位置填3个数；方向填3个phi/theta/xi角度或4个w/x/y/z四元数");
            PoseInput p;
            p.position = {t[0], t[1], t[2]};
            p.orientation = q;
            p.encoding = q.size() == 4 ? OrientationEncoding::RawQuaternion
                                       : OrientationEncoding::LegacyDegrees;
            *entry.first = p;
        }
        validate_scene_parameters(next);
        next.parameters.push_back(
            {"epsilon", next.epsilon->str(), "GUI editor on Start SSS / Save"});
        next.parameters.push_back(
            {"max_boxes", std::to_string(*next.max_boxes), "GUI editor on Start SSS / Save"});
        next.parameters.push_back(
            {"robot_leg", next.robot_leg->str(), "GUI editor on Start SSS / Save"});
        return next;
    }
    void load(std::filesystem::path path, bool append = false) {
        if (busy)
            return;
        ++version;
        auto serial = version;
        playing = false;
        last_planner.reset();
        plan_snapshot = {};
        plan_origin = {};
        active_stage = L"空闲";
        pose_cancel = true;
        pose_known = false;
        loaded = false;
        mesh = {};
        touch();
        set_message(L"正在载入：" + path.filename().wstring());
        SetWindowTextW(window,
                       (L"SE(3) SSS 研究工具 — 正在载入 " + path.filename().wstring()).c_str());
        Scene prior = scene;
        start_job([this, path, append, prior = std::move(prior), serial]() mutable {
            auto incoming = load_input(path);
            if (append) {
                for (auto &m : incoming.meshes)
                    prior.meshes.push_back(std::move(m));
                for (auto &s : incoming.sources)
                    prior.sources.push_back(std::move(s));
                incoming = std::move(prior);
            }
            complete_preview_scene(incoming);
            validate_scene_parameters(incoming);
            auto geom = std::make_shared<ObstacleGeometry>(incoming);
            auto e = new Event;
            e->kind = Event::Loaded;
            e->version = serial;
            e->scene = std::move(incoming);
            e->geometry = std::move(geom);
            e->path = path;
            post(e);
        });
    }
    void begin_plan() {
        if (!loaded || busy)
            return;
        try {
            scene = read_form();
            start_view = represent_pose(*scene.start, 32);
            goal_view = represent_pose(*scene.goal, 32);
            std::size_t used = 0;
            auto text = utf8(get(Seconds));
            double seconds = std::stod(text, &used);
            if (used != text.size() || !std::isfinite(seconds) || seconds < 0)
                throw std::runtime_error("时间预算需为非负秒数，0表示不限时");
            auto captured = scene;
            auto geom = geometry;
            auto serial = version;
            playing = false;
            last_planner.reset();
            plan_snapshot = {};
            plan_origin = {};
            active_stage = L"空闲";
            pose_known = false;
            active_stage = L"端点初始化";
            live_rotation = {};
            SendMessageW(controls[Mode], CB_SETCURSEL, 1, 0);
            record("SSS_start epsilon=" + scene.epsilon->str() + " max_nodes=" +
                   std::to_string(*scene.max_boxes) + " max_seconds=" + std::to_string(seconds) +
                   " heuristic=component_graph_distance_depth2_goal_chord_fair32");
            set_message(L"SSS正在运行；使用ε=" + wide(scene.epsilon->str()) + L"，盒预算=" +
                        std::to_wstring(*scene.max_boxes));
            start_job([this, captured = std::move(captured), geom, serial, seconds]() mutable {
                auto planner = std::make_shared<SSSPlanner>(std::move(captured),
                                                            PlanOptions{0, seconds}, geom);
                {
                    std::lock_guard<std::mutex> lock(planner_mutex);
                    active_planner = planner;
                }
                planner->run([this, planner, serial](const PlanProgress &p) {
                    auto e = new Event;
                    e->kind = Event::Snapshot;
                    e->version = serial;
                    e->progress = p;
                    std::array<Vec3, 2> slice;
                    {
                        std::lock_guard<std::mutex> lock(slice_mutex);
                        slice = live_slice_bounds;
                    }
                    e->live_rotation =
                        rotation_slice(*planner, slice, display_depth, display_limit);
                    e->snapshot = translation_snapshot(planner->tree().translations(),
                                                       display_depth, display_limit, planner.get());
                    e->origin_snapshot = origin_snapshot(e->snapshot, *planner);
                    post(e);
                });
                auto e = new Event;
                e->kind = Event::Planned;
                e->version = serial;
                e->planner = planner;
                e->snapshot = translation_snapshot(planner->tree().translations(), display_depth,
                                                   display_limit, planner.get());
                e->origin_snapshot = origin_snapshot(e->snapshot, *planner);
                record("SSS_finished status=" +
                       std::string(plan_status_name(planner->result().status)) +
                       " nodes=" + std::to_string(planner->tree().size()) +
                       " seconds=" + std::to_string(planner->result().seconds));
                post(e);
                {
                    std::lock_guard<std::mutex> lock(planner_mutex);
                    active_planner.reset();
                }
            });
        } catch (const std::exception &e) {
            set_message(L"参数未生效：" + wide(e.what()));
        }
    }
    void cancel() {
        cancel_request = true;
        std::lock_guard<std::mutex> lock(planner_mutex);
        if (active_planner)
            active_planner->cancel();
        record("user_cancel");
    }
    void pose_check() {
        if (!loaded || !geometry || pose_busy || playing)
            return;
        if (pose_worker.joinable())
            pose_worker.join();
        pose_cancel = false;
        pose_busy = true;
        auto serial = version, pv = pose_version;
        auto position = preview_t;
        auto quaternion = preview_q;
        auto geom = geometry;
        auto leg = *scene.robot_leg;
        requested_pose = pv;
        pose_worker = std::thread([this, serial, pv, position, quaternion, geom, leg]() {
            detail::ScopedComputationControl control([this] { return pose_cancel.load(); });
            auto e = new Event;
            e->kind = Event::Pose;
            e->version = serial;
            e->pose_version = pv;
            try {
                e->pose = exact_pose_collision(*geom, position, quaternion, leg);
            } catch (const std::exception &error) {
                e->reason = error.what();
            }
            post(e);
            pose_busy = false;
        });
    }
    void classify_box(bool whole) {
        if (!loaded || busy)
            return;
        auto serial = version, selection = selection_version;
        auto captured = scene;
        auto bounds = selected_bounds;
        auto path = whole ? std::vector<unsigned>{} : rpath(selected_r);
        auto key = whole ? std::string("ALL") : rkey(selected_r);
        auto geom = geometry;
        const bool origin = show_origin();
        set_message(L"正在判定所选谓词…");
        start_job([this, serial, selection, captured = std::move(captured), bounds, path, key,
                   whole, geom, origin]() {
            ProductTree tree(bounds);
            NodeId id = 0;
            for (auto code : path)
                id = tree.split(id, SplitSide::Rotation).at(code);
            SoftClassifier classifier(tree, captured, geom);
            const auto state =
                origin ? classifier.classify_origin(0) : classifier.classify(id).state;
            auto e = new Event;
            e->kind = Event::Box;
            e->version = serial;
            e->selection = selection;
            e->box_state = state;
            e->box_key = key;
            e->whole = whole;
            e->origin = origin;
            post(e);
        });
    }
    void split_t() {
        if (!loaded || !research_t)
            return;
        if (selected_t.depth >= 64) {
            set_message(L"研究显示选区支持到64层；当前已达该层。");
            return;
        }
        SendMessageW(controls[Mode], CB_SETCURSEL, 0, 0);
        NodeId id = 0;
        for (unsigned level = 0; level < std::min(selected_t.depth, 64u); ++level)
            id = research_t->split(id).at(selected_t.translation_child(level));
        scene.max_boxes = ExactDecimal::parse(utf8(get(Budget))).unsigned_integer();
        if (research_t->size() + 8 > scene.max_boxes.value_or(400000)) {
            set_message(L"研究细分已达当前盒预算；调大预算后再细分。");
            return;
        }
        auto children = research_t->split(id);
        NodeId chosen = children.front();
        const auto &n = research_t->node(chosen);
        DisplayBox b;
        b.id = n.id;
        b.depth = n.level;
        for (int axis = 0; axis < 3; ++axis) {
            b.lo[axis] = approximate(n.box.lo[axis]);
            b.hi[axis] = approximate(n.box.hi[axis]);
        }
        auto current = chosen;
        while (research_t->node(current).parent != no_node) {
            auto &node = research_t->node(current);
            if (node.level <= 64)
                b.set_translation_child(node.level - 1, node.child_code);
            current = node.parent;
        }
        rebuild_research();
        select_t(b);
        set_message(L"已切换到研究R3模板并细分；子盒继承已认证的FREE/"
                    L"STUCK，MIXED子盒可重新判定。可切回规划R3投影。");
        record("research_T_split depth=" + std::to_string(b.depth));
    }
    void split_r() {
        if (!loaded || rotation_tree().size() < 5)
            return;
        auto selected_path = rpath(selected_r);
        SendMessageW(controls[Mode], CB_SETCURSEL, 0, 0);
        NodeId id = 0;
        for (auto code : selected_path)
            id = research_r.split(id).at(code);
        selected_r = id;
        if (rotation_tree().node(id).level >= 64) {
            set_message(L"研究显示选区支持到64层。");
            return;
        }
        while (!rotation_tree().node(id).leaf()) {
            auto children = rotation_tree().node(id).children;
            NodeId next = children.front();
            for (auto child : children) {
                bool inside = true;
                const auto &n = rotation_tree().node(child);
                for (int k = 0; k < 4; ++k)
                    if (preview_q[k] < n.box.lo[k] || n.box.hi[k] < preview_q[k])
                        inside = false;
                if (inside) {
                    next = child;
                    break;
                }
            }
            id = next;
        }
        scene.max_boxes = ExactDecimal::parse(utf8(get(Budget))).unsigned_integer();
        if (rotation_tree().size() + 8 > scene.max_boxes.value_or(400000)) {
            set_message(L"旋转研究树已达盒预算，请增加预算。");
            return;
        }
        auto child = research_r.split(id).front();
        rebuild_rotation();
        select_r(child);
        set_message(L"已细分旋转盒。盒内范围随深度缩小，可切换“整个图册”研究更大旋转。");
        record("research_R_split " + rkey(child));
    }
    void focus_selected() {
        for (int k = 0; k < 3; ++k)
            left_camera.focus[k] =
                approximate((selected_bounds[0][k] + selected_bounds[1][k]) * D("0.5"));
        left_camera.distance =
            std::max(1e-24, approximate(selected_bounds[1][0] - selected_bounds[0][0]) * 4);
        if (selected_r < rotation_tree().size()) {
            auto &n = rotation_tree().node(selected_r);
            int j = 0;
            double width = 2;
            for (int k = 0; k < 4; ++k)
                if (k != n.chart) {
                    right_camera.focus[j++] = approximate((n.box.lo[k] + n.box.hi[k]) * D("0.5"));
                    width = approximate(n.box.hi[k] - n.box.lo[k]);
                }
            right_camera.distance = std::max(1e-24, width * 4);
        }
        touch();
    }
    void reset_camera() {
        left_camera = {};
        right_camera = {};
        right_camera.distance = 7;
        right_camera.pitch = 58;
        if (loaded) {
            for (int k = 0; k < 3; ++k)
                left_camera.focus[k] =
                    approximate(((*scene.domain)[0][k] + (*scene.domain)[1][k]) * D("0.5"));
            left_camera.distance = approximate((*scene.domain)[1][0] - (*scene.domain)[0][0]) * 2.5;
        }
        touch();
    }
    void save(bool plan_file) {
        if (!loaded)
            return;
        try {
            auto path = dialog(window, true, L"JSON 文件\0*.json\0所有文件\0*.*\0", L"json");
            if (path.empty())
                return;
            std::string data;
            if (plan_file) {
                if (!last_planner) {
                    set_message(L"尚无规划结果可导出。");
                    return;
                }
                data = plan_report(*last_planner, false);
            } else {
                scene = read_form();
                start_view = represent_pose(*scene.start, 32);
                goal_view = represent_pose(*scene.goal, 32);
                data = scene_document(scene);
                touch();
            }
            std::ofstream out(path, std::ios::binary);
            if (!out)
                throw std::runtime_error("无法写入所选文件");
            out << data;
            record("export " + path.u8string());
            set_message(L"已导出：" + path.filename().wstring());
        } catch (const std::exception &e) {
            set_message(wide(e.what()));
        }
    }
    void event(std::unique_ptr<Event> e) {
        if (e->version != version)
            return;
        if (e->kind == Event::Loaded) {
            busy = false;
            enable_form(true);
            scene = std::move(e->scene);
            geometry = e->geometry;
            filename = e->path;
            loaded = true;
            mesh = mesh_draw(scene);
            fill_form();
            make_research();
            reset_camera();
            const DisplayBox *chosen = nullptr;
            for (const auto &b : research_snapshot.boxes) {
                bool inside = true;
                for (int k = 0; k < 3; ++k)
                    if (approximate(scene.start->position[k]) < b.lo[k] ||
                        b.hi[k] < approximate(scene.start->position[k]))
                        inside = false;
                if (inside) {
                    chosen = &b;
                    break;
                }
            }
            if (chosen)
                select_t(*chosen);
            else if (!research_snapshot.boxes.empty())
                select_t(research_snapshot.boxes.front());
            SetWindowTextW(window,
                           (L"SE(3) SSS 研究工具 — " + filename.filename().wstring()).c_str());
            set(Filename, L"当前文件：" + filename.wstring() + L"    三角面 " +
                              std::to_wstring(mesh.triangles.size()) +
                              L"；方向：3个φ/θ/ξ角度或4个w/x/y/z四元数");
            set_message(L"场景已替换。灰色为障碍；红色为当前姿态确认接触，MIXED盒另用黄色。");
            for (const auto &warning : scene.warnings)
                if (warning.find("Viewer preview defaults") == 0)
                    message += L" 该输入只有几何，工作域、腿长、起终点为预览默认值，请先编辑。";
            record("loaded " + filename.u8string() + " epsilon=" + scene.epsilon->str() +
                   " faces=" + std::to_string(mesh.triangles.size()));
            if (selftest) {
                set(Epsilon, L"0.0625");
                set(Budget, L"5000");
                for (int i = 0; i < 6; ++i)
                    split_t();
                for (int i = 0; i < 7; ++i)
                    split_r();
                smoke_rdepth = rotation_tree().node(selected_r).level;
                SendMessageW(controls[Depth], TBM_SETPOS, TRUE, 16);
                display_depth = 16;
                rebuild_research();
                begin_plan();
            }
        } else if (e->kind == Event::Snapshot) {
            if (last_planner)
                return;
            plan_snapshot = std::move(e->snapshot);
            plan_origin = std::move(e->origin_snapshot);
            const auto &phase = e->progress.phase;
            active_stage = (phase == "AOB_stage" || phase == "AOB_start_initialization" ||
                            phase == "AOB_goal_initialization")
                               ? L"AOB-stage"
                           : phase == "O_stage" || phase == "frontier_search" ? L"O-stage"
                           : phase == "path_extraction"                       ? L"路径验证"
                                                                              : L"端点初始化";
            live_rotation = std::move(e->live_rotation);
            rebuild_rotation();
            std::wostringstream m;
            m << L"SSS：总盒数 " << e->progress.nodes << L"，细分 " << e->progress.expansions
              << L"，待处理 " << e->progress.queued << L"，耗时 " << int(e->progress.seconds)
              << L" 秒；ε=" << wide(scene.epsilon->str());
            message = m.str();
            touch();
        } else if (e->kind == Event::Planned) {
            busy = false;
            enable_form(true);
            last_planner = e->planner;
            active_stage = L"已结束";
            SendMessageW(controls[Mode], CB_SETCURSEL, 1, 0);
            selected_r = last_planner->tree().rotations().size() > 1
                             ? last_planner->tree().rotations().node(0).children[0]
                             : research_r.node(0).children[0];
            changed_pose();
            plan_snapshot = std::move(e->snapshot);
            plan_origin = std::move(e->origin_snapshot);
            SendMessageW(controls[Mode], CB_SETCURSEL, 1, 0);
            rebuild_rotation();
            auto &r = last_planner->result();
            set_message(L"规划结果：" + wide(plan_status_name(r.status)) + L"；盒数 " +
                        std::to_wstring(last_planner->tree().size()) + L"；" + wide(r.reason));
            record("result certificate=" +
                   std::to_string(last_planner->result().status == PlanStatus::Path &&
                                  last_planner->validate_path()));
            touch();
            if (selftest)
                finish_smoke();
        } else if (e->kind == Event::Pose) {
            if (e->pose_version == pose_version) {
                if (e->reason.empty()) {
                    last_pose = e->pose;
                    pose_known = true;
                    record(std::string("pose ") + (last_pose.colliding ? "COLLIDING " : "FREE ") +
                           last_pose.reason);
                } else {
                    pose_known = false;
                    message = L"当前姿态未决：" + wide(e->reason);
                }
                touch();
            }
        } else if (e->kind == Event::Box) {
            busy = false;
            enable_form(true);
            if (e->selection == selection_version) {
                CellMark mark = e->box_state == SoftState::Free    ? CellMark::Free
                                : e->box_state == SoftState::Stuck ? CellMark::Stuck
                                : e->box_state == SoftState::Mixed ? CellMark::Mixed
                                                                   : CellMark::Unresolved;
                if (e->origin)
                    research_origin_states[selected_t.id] = mark;
                else if (e->whole)
                    translation_states[selected_t.id] = mark;
                else
                    rotation_states[{translation_key(), e->box_key}] = mark;
                rebuild_research();
                set_message(L"研究盒判定：" + wide(soft_state_name(e->box_state)) +
                            L"。当前姿态独立判定；研究细分不计入规划证书。");
                record("research_classification " + e->box_key + " " +
                       soft_state_name(e->box_state));
            }
        } else {
            busy = false;
            enable_form(true);
            set_message(L"任务未完成：" + wide(e->reason));
            record("task_error " + e->reason);
            if (selftest) {
                smoke_exit = 1;
                PostMessageW(window, WM_CLOSE, 0, 0);
            }
        }
        refresh_status();
    }
    void refresh_status() {
        if (!controls.count(Status))
            return;
        std::wostringstream out;
        out << L"当前阶段 " << active_stage << L" ｜ 显示 "
            << (show_origin() ? L"O-predicate" : L"AOB-predicate") << L" ｜ " << message << L"\r\n";
        if (loaded) {
            auto &s = current_snapshot();
            out << L"R3：数据最大深度 " << s.actual_depth << L" / 显示深度 " << display_depth.load()
                << L"；符合深度 " << s.eligible << L"，上限截取 " << s.boxes.size()
                << L"，实际绘制 " << renderer.drawn(0) << L"（像素省略 " << renderer.pixel_hidden(0)
                << L"）；上限 " << display_limit.load()
                << (renderer.instanced_boxes() ? L"；显卡加速。" : L"；兼容显示最多2万盒。");
            out << L"\r\n当前机器人位置 " << values(preview_t) << L"；SO3选盒深度 "
                << (rotation_tree().size() > selected_r ? rotation_tree().node(selected_r).level
                                                        : 0)
                << L"；当前姿态："
                << (pose_known ? (last_pose.colliding ? L"确认碰撞 / 接触" : L"确认无碰撞")
                               : L"待判定 / 未决")
                << L"。绿=存在FREE分支，红=STUCK，黄=MIXED，紫=未决，灰=未判定。";
        }
        SetWindowTextW(controls[Status], out.str().c_str());
    }
    void layout() {
        RECT r;
        GetClientRect(window, &r);
        int w = r.right, h = r.bottom;
        auto place = [&](int id, int x, int y, int width, int height = 27) {
            if (controls.count(id))
                MoveWindow(controls[id], x, y, width, height, TRUE);
        };
        int x = 8;
        for (auto item : {std::make_pair(Open, 130), {AddOff, 105}, {SaveScene, 100}}) {
            place(item.first, x, 8, item.second);
            x += item.second + 6;
        }
        place(Epsilon, 392, 8, 88);
        place(Budget, 537, 8, 104);
        place(Seconds, 691, 8, 55);
        place(Plan, 754, 8, 100);
        place(Cancel, 861, 8, 70);
        place(Export, 938, 8, 110);
        place(Play, 1055, 8, 85);
        place(Restart, 1147, 8, 80);
        place(Focus, 1234, 8, 105);
        place(StartT, 76, 43, 195);
        place(StartQ, 357, 43, 235);
        place(GoalT, 665, 43, 195);
        place(GoalQ, 948, 43, 235);
        place(Leg, 1244, 43, 90);
        place(Filename, 8, 77, w - 16, 24);
        if (canvas)
            MoveWindow(canvas, 8, 106, w - 16, std::max(210, h - 390), TRUE);
        int y = h - 276;
        place(DepthLabel, 8, y, 70);
        place(LimitLabel, 280, y, 180);
        place(OpacityLabel, 8, y + 106, 65);
        place(SpeedLabel, 8, y + 137, 88);
        place(Depth, 80, y, 190);
        place(Limit, 466, y, 105);
        place(ApplyLimit, 578, y, 75);
        place(Mode, 662, y, 125, 200);
        place(Filter, 794, y, 105, 200);
        place(Robot, 909, y, 100);
        place(Ghosts, 1014, y, 120);
        place(Slice, 1140, y, 75);
        place(SliceValue, 1220, y, std::max(80, w - 1230));
        y += 35;
        x = 8;
        for (auto item : {std::make_pair(SplitT, 115),
                          {SplitR, 115},
                          {ClassifyT, 173},
                          {ClassifyR, 143},
                          {CheckPose, 135},
                          {SetStart, 140},
                          {SetGoal, 140},
                          {ResetCamera, 110}}) {
            place(item.first, x, y, item.second);
            x += item.second + 6;
        }
        place(PredicateView, 1100, y, 230, 180);
        y += 36;
        place(Range, 8, y, 200, 200);
        place(Opacity, 76, y + 35, 130);
        place(Speed, 100, y + 66, 80);
        for (int k = 0; k < 3; ++k) {
            place(AxisLabel0 + k, 220, y + 31 * k, 390, 27);
            place(Axis0 + k, 616, y + 31 * k, std::max(300, w - 630), 27);
        }
        place(Status, 8, h - 92, w - 16, 88);
        touch();
    }
    void create_controls() {
        font = CreateFontW(-15, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                           OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                           DEFAULT_PITCH, L"Microsoft YaHei UI");
        for (auto item : {std::make_pair(Open, L"打开 JSON / OFF"),
                          {AddOff, L"追加OFF障碍"},
                          {SaveScene, L"保存场景"},
                          {Plan, L"开始 SSS"},
                          {Cancel, L"取消任务"},
                          {Export, L"导出规划报告"},
                          {Play, L"播放 / 暂停"},
                          {Restart, L"从头播放"},
                          {Focus, L"定位所选盒"},
                          {ApplyLimit, L"应用上限"},
                          {SplitT, L"细分所选R3"},
                          {SplitR, L"细分所选SO3"},
                          {ClassifyT, L"判定R3×全部旋转"},
                          {ClassifyR, L"判定所选旋转盒"},
                          {CheckPose, L"检查当前姿态"},
                          {SetStart, L"当前姿态设起点"},
                          {SetGoal, L"当前姿态设终点"},
                          {ResetCamera, L"重置相机"}})
            control(item.first, L"BUTTON", item.second, BS_PUSHBUTTON | WS_TABSTOP);
        for (auto item : {std::make_pair(Epsilon, L"0.1"),
                          {Budget, L"400000"},
                          {Seconds, L"30"},
                          {StartT, L"0,0,0"},
                          {StartQ, L"1,0,0,0"},
                          {GoalT, L"0,0,0"},
                          {GoalQ, L"1,0,0,0"},
                          {Leg, L"1"},
                          {Limit, L"200000"},
                          {Speed, L"1"}})
            control(item.first, L"EDIT", item.second, WS_BORDER | ES_AUTOHSCROLL | WS_TABSTOP);
        for (int id : {Mode, Filter, Range, PredicateView})
            control(id, L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP);
        for (auto s : {L"O-stage / O-predicate", L"AOB-stage / AOB-predicate"})
            SendMessageW(controls[PredicateView], CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(s));
        SendMessageW(controls[PredicateView], CB_SETCURSEL, 1, 0);
        for (auto s : {L"研究R3模板", L"规划R3投影"})
            SendMessageW(controls[Mode], CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(s));
        SendMessageW(controls[Mode], CB_SETCURSEL, 0, 0);
        for (auto s : {L"全部状态", L"未判定", L"FREE", L"STUCK", L"MIXED", L"ε小盒", L"未决"})
            SendMessageW(controls[Filter], CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(s));
        SendMessageW(controls[Filter], CB_SETCURSEL, 0, 0);
        for (auto s : {L"旋转范围：所选盒", L"旋转范围：整个图册"})
            SendMessageW(controls[Range], CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(s));
        SendMessageW(controls[Range], CB_SETCURSEL, 0, 0);
        for (auto item : {std::make_pair(Robot, L"显示机器人"),
                          {Ghosts, L"显示起点/终点"},
                          {Slice, L"Z切片"}}) {
            control(item.first, L"BUTTON", item.second, BS_AUTOCHECKBOX | WS_TABSTOP);
            SendMessageW(controls[item.first], BM_SETCHECK,
                         item.first == Slice ? BST_UNCHECKED : BST_CHECKED, 0);
        }
        for (int id : {Depth, SliceValue, Axis0, Axis1, Axis2, Opacity}) {
            control(id, TRACKBAR_CLASSW, L"", TBS_HORZ | TBS_NOTICKS | WS_TABSTOP);
            SendMessageW(controls[id], TBM_SETRANGE, TRUE, MAKELPARAM(0, id == Depth ? 64 : 1000));
            SendMessageW(controls[id], TBM_SETPOS, TRUE,
                         id == Depth     ? 8
                         : id == Opacity ? 230
                                         : 500);
        }
        control(DepthLabel, L"STATIC", L"显示深度");
        control(LimitLabel, L"STATIC", L"显示上限（非规划预算）");
        control(OpacityLabel, L"STATIC", L"障碍透明");
        control(SpeedLabel, L"STATIC", L"播放倍速");
        for (int k = 0; k < 3; ++k)
            control(AxisLabel0 + k, L"STATIC", L"", SS_LEFT);
        control(Filename, L"STATIC", L"", SS_LEFT);
        control(Status, L"STATIC", L"", SS_LEFT);
        label(L"ε", 368, 10, 20);
        label(L"盒预算", 487, 10, 48);
        label(L"秒数", 650, 10, 40);
        label(L"起点位置", 8, 47, 65);
        label(L"方向", 309, 47, 45);
        label(L"终点位置", 598, 47, 65);
        label(L"方向", 900, 47, 45);
        label(L"腿长", 1192, 47, 48);
        EnableWindow(controls[Cancel], FALSE);
    }
    void command(int id, int notification) {
        try {
            if (notification == EN_CHANGE && loaded && !busy &&
                (id == Epsilon || id == Budget || id == StartT || id == StartQ || id == GoalT ||
                 id == GoalQ || id == Leg)) {
                playing = false;
                last_planner.reset();
                plan_snapshot = {};
                plan_origin = {};
                active_stage = L"空闲";
                if (research_r.size() > 4) {
                    selected_r = research_r.node(0).children.front();
                    changed_pose();
                }
                touch();
                message = L"参数已编辑；点击开始SSS或保存场景应用。旧路径已失效。";
            }
            if (id == Open || id == AddOff) {
                auto path = dialog(window, false,
                                   L"场景 JSON / OFF / CUBE\0*.json;*.off;*.cube\0所有文件\0*.*\0");
                if (!path.empty())
                    load(path, id == AddOff && loaded);
            } else if (id == Plan)
                begin_plan();
            else if (id == Cancel)
                cancel();
            else if (id == SaveScene)
                save(false);
            else if (id == Export)
                save(true);
            else if (id == SplitT)
                split_t();
            else if (id == SplitR)
                split_r();
            else if (id == ClassifyT)
                classify_box(true);
            else if (id == ClassifyR)
                classify_box(false);
            else if (id == CheckPose) {
                requested_pose = ~std::uint64_t(0);
                pose_check();
            } else if (id == SetStart || id == SetGoal) {
                if (!loaded)
                    return;
                set(id == SetStart ? StartT : GoalT, values(preview_t));
                set(id == SetStart ? StartQ : GoalQ,
                    values(std::vector<ExactDecimal>(preview_q.begin(), preview_q.end())));
                set_message(L"已写入起终点编辑框；开始SSS或保存场景时使用这些精确值。");
            } else if (id == Focus)
                focus_selected();
            else if (id == ResetCamera)
                reset_camera();
            else if (id == ApplyLimit) {
                auto value = ExactDecimal::parse(utf8(get(Limit))).unsigned_integer();
                if (!value)
                    throw std::runtime_error("显示上限必须大于0");
                display_limit = std::size_t(value);
                rebuild_research();
                refresh_plan_views();
                record("display_limit=" + std::to_string(value));
            } else if (id == Play || id == Restart) {
                if (!last_planner || last_planner->result().status != PlanStatus::Path) {
                    set_message(L"尚无认证路径可播放；当前机器人仍可通过右侧旋转控制。");
                    return;
                }
                if (id == Restart)
                    playback = 0;
                playing = id == Restart ? true : !playing;
                pose_known = false;
                last_tick = std::chrono::steady_clock::now();
                touch(false);
            } else if (id == Range && notification == CBN_SELCHANGE)
                changed_pose();
            else if ((id == Mode || id == Filter || id == PredicateView) &&
                     notification == CBN_SELCHANGE) {
                if (id == Mode && rotation_tree().size() > 4) {
                    selected_r = rotation_tree().node(0).children.front();
                    for (int k = 0; k < 3; ++k)
                        SendMessageW(controls[Axis0 + k], TBM_SETPOS, TRUE, 500);
                    changed_pose();
                }
                rebuild_rotation();
                touch();
            } else if ((id == Robot || id == Ghosts || id == Slice) && notification == BN_CLICKED)
                touch();
            else if (id == Leg && notification == EN_KILLFOCUS && loaded && !busy) {
                auto leg = ExactDecimal::parse(utf8(get(Leg)));
                if (leg.sign() <= 0)
                    throw std::runtime_error("腿长必须为正");
                scene.robot_leg = leg;
                changed_pose();
            }
        } catch (const std::exception &e) {
            set_message(L"未应用：" + wide(e.what()));
        }
    }
    void scroll(HWND h) {
        int id = GetDlgCtrlID(h);
        if (id == Depth) {
            display_depth = unsigned(slider(Depth));
            rebuild_research();
            refresh_plan_views();
            set_message(L"显示深度只筛选已有数据；数据不足时请细分研究盒。像素太小的格子会省略，放"
                        L"大选区可查看。");
        } else if (id >= Axis0 && id <= Axis2)
            changed_pose();
        else
            touch(id != Opacity);
    }
    void timer() {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_tick).count();
        last_tick = now;
        if (playing && last_planner) {
            double speed = 1;
            try {
                speed = std::stod(utf8(get(Speed)));
            } catch (...) {
            }
            playback += dt * .05 * std::clamp(speed, .05, 20.0);
            if (playback >= 1) {
                playback = 1;
                playing = false;
            }
            auto point = sample_path(*last_planner, playback);
            preview_t = point.translation;
            preview_q = point.quaternion;
            ++pose_version;
            pose_changed = now;
            pose_known = false;
            touch(false);
        } else if (loaded && !pose_busy && requested_pose != pose_version &&
                   now - pose_changed > std::chrono::milliseconds(250))
            pose_check();
        if (dirty) {
            if (selftest)
                draw();
            else
                InvalidateRect(canvas, nullptr, FALSE);
        }
    }
    void draw() {
        RECT bounds;
        GetClientRect(canvas, &bounds);
        int w = std::max(1L, bounds.right), h = std::max(1L, bounds.bottom), left = w * 62 / 100;
        rects[0] = {0, 0, left, h};
        for (int i = 0; i < 4; ++i)
            rects[i + 1] = {left + (i % 2) * (w - left) / 2, (i / 2) * h / 2, (w - left) / 2,
                            h / 2};
        renderer.begin(w, h);
        renderer.view(0, rects[0], left_camera);
        if (loaded) {
            double z = approximate((*scene.domain)[0][2]) +
                       double(slider(SliceValue)) * .001 *
                           approximate((*scene.domain)[1][2] - (*scene.domain)[0][2]);
            renderer.boxes(0, current_snapshot().boxes, left_camera, revision,
                           int(SendMessageW(controls[Filter], CB_GETCURSEL, 0, 0)), checked(Slice),
                           z, dragging);
            renderer.mesh(mesh, left_camera, float(slider(Opacity)) * .001f,
                          pose_known && last_pose.colliding ? last_pose.source : std::string{});
            renderer.named_geometry(mesh, left_camera);
            if (last_planner)
                renderer.path(last_planner->result().waypoints, left_camera);
            std::array<double, 3> lo{}, hi{}, t{};
            std::array<double, 4> q{};
            for (int k = 0; k < 3; ++k) {
                lo[k] = approximate(selected_bounds[0][k]);
                hi[k] = approximate(selected_bounds[1][k]);
                t[k] = approximate(preview_t[k]);
            }
            for (int k = 0; k < 4; ++k)
                q[k] = approximate(preview_q[k]);
            renderer.line_box(lo, hi, left_camera, {255, 222, 93, 255}, 2);
            if (checked(Ghosts)) {
                std::array<double, 3> a{}, b{};
                for (int k = 0; k < 3; ++k) {
                    a[k] = approximate(scene.start->position[k]);
                    b[k] = approximate(scene.goal->position[k]);
                }
                renderer.robot(a, start_view.display_quaternion, approximate(*scene.robot_leg),
                               left_camera, {.25f, 1, .45f, .25f});
                renderer.robot(b, goal_view.display_quaternion, approximate(*scene.robot_leg),
                               left_camera, {1, .3f, .8f, .25f});
            }
            if (checked(Robot)) {
                renderer.robot(t, q, approximate(*scene.robot_leg), left_camera,
                               pose_known
                                   ? (last_pose.colliding ? std::array<float, 4>{1, .2f, .15f, .9f}
                                                          : std::array<float, 4>{.2f, 1, .6f, .9f})
                                   : std::array<float, 4>{.2f, .7f, 1, .9f});
                ++robot_frames;
            }
        }
        renderer.axes(left_camera);
        renderer.text(rects[0],
                      "R3 | drag: orbit, right drag: pan, wheel: zoom | click: select box");
        for (int i = 0; i < 4; ++i) {
            renderer.view(i + 1, rects[i + 1], right_camera);
            renderer.boxes(i + 1, rotation_boxes[i], right_camera, revision, 0, false, 0, dragging);
            renderer.line_box({-1, -1, -1}, {1, 1, 1}, right_camera, {140, 164, 191, 200});
            if (loaded && rotation_tree().size() > selected_r &&
                rotation_tree().node(selected_r).chart == i) {
                const auto &n = rotation_tree().node(selected_r);
                std::array<double, 3> lo{}, hi{};
                int a = 0;
                for (int k = 0; k < 4; ++k)
                    if (k != i) {
                        lo[a] = approximate(n.box.lo[k]);
                        hi[a++] = approximate(n.box.hi[k]);
                    }
                renderer.line_box(lo, hi, right_camera, {255, 222, 93, 255}, 2);
            }
            renderer.axes(right_camera);
            std::string label =
                (last_planner && SendMessageW(controls[Mode], CB_GETCURSEL, 0, 0) == 1
                     ? "Plan slice | "
                     : "Research | ") +
                std::string("SO3_hat C") + std::to_string(i) + " | " + std::string(1, "wxyz"[i]) +
                " = -1";
            renderer.text(rects[i + 1], label);
        }
        if (selftest && smoke_done) {
            auto pixels = renderer.bright_pixels(w, h);
            if (pixels < 100 || robot_frames == 0)
                smoke_exit = 1;
            write_smoke(pixels);
            smoke_done = false;
            PostMessageW(window, WM_CLOSE, 0, 0);
        }
        renderer.finish();
        dirty = false;
        refresh_status();
    }
    int viewport(int x, int y) {
        for (int i = 0; i < 5; ++i) {
            auto &r = rects[i];
            if (x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h)
                return i;
        }
        return 0;
    }
    void mouse_down(int x, int y) {
        dragging = true;
        moved = false;
        drag_view = viewport(x, y);
        mouse_x = x;
        mouse_y = y;
        SetCapture(canvas);
    }
    void mouse_move(int x, int y, WPARAM keys) {
        if (!dragging)
            return;
        int dx = x - mouse_x, dy = y - mouse_y;
        if (std::abs(dx) + std::abs(dy) > 1)
            moved = true;
        auto &c = drag_view ? right_camera : left_camera;
        if (keys & MK_RBUTTON) {
            double scale = c.distance * .0015;
            c.focus[0] -= dx * scale;
            c.focus[1] += dy * scale;
        } else {
            c.yaw += dx * .4;
            c.pitch = std::clamp(c.pitch + dy * .4, -89.0, 89.0);
        }
        mouse_x = x;
        mouse_y = y;
        touch();
    }
    void mouse_up(int x, int y, bool left) {
        if (!dragging)
            return;
        dragging = false;
        ReleaseCapture();
        if (left && !moved && loaded) {
            int view = viewport(x, y);
            const auto &boxes = view ? rotation_boxes[view - 1] : current_snapshot().boxes;
            if (dirty)
                draw();
            auto id = renderer.pick(view, x, y, boxes);
            if (id != no_node) {
                if (view) {
                    if (!busy || active_stage == L"空闲")
                        select_r(id);
                } else
                    for (const auto &b : boxes)
                        if (b.id == id) {
                            select_t(b);
                            break;
                        }
            }
        }
        touch();
    }
    void wheel(int x, int y, int delta) {
        auto &c = viewport(x, y) ? right_camera : left_camera;
        c.distance = std::clamp(c.distance * std::pow(.85, double(delta) / 120), 1e-24, 1e24);
        touch();
    }
    void finish_smoke() {
        smoke_exit = 0;
        if (last_planner->result().status != PlanStatus::Path || !last_planner->validate_path() ||
            *scene.epsilon != D("0.0625") || research_snapshot.actual_depth <= 8 ||
            smoke_rdepth <= 8)
            smoke_exit = 1;
        auto a = sample_path(*last_planner, .1), b = sample_path(*last_planner, .9);
        if (a.translation == b.translation)
            smoke_exit = 1;
        preview_t = b.translation;
        preview_q = b.quaternion;
        smoke_done = true;
        touch();
    }
    void write_smoke(std::size_t pixels) {
        std::ofstream out(project_root() / L"logs/native_viewer_smoke.json");
        out << "{\n  \"passed\":" << (smoke_exit == 0 ? "true" : "false")
            << ",\n  \"epsilonApplied\":\"" << scene.epsilon->str()
            << "\",\n  \"R3depth\":" << research_snapshot.actual_depth
            << ",\n  \"Rdepth\":" << smoke_rdepth
            << ",\n  \"charts\":4,\n  \"brightPixels\":" << pixels
            << ",\n  \"robotFrames\":" << robot_frames
            << ",\n  \"instancedBoxes\":" << (renderer.instanced_boxes() ? "true" : "false")
            << ",\n  \"OpenGL\":\"" << renderer.version() << "\"\n}\n";
    }
    void close() {
        cancel();
        pose_cancel = true;
        if (worker.joinable())
            worker.join();
        if (pose_worker.joinable())
            pose_worker.join();
        renderer.shutdown(canvas);
        if (font)
            DeleteObject(font);
    }
};
LRESULT CALLBACK CanvasProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    auto app = reinterpret_cast<App *>(GetWindowLongPtrW(h, GWLP_USERDATA));
    if (m == WM_NCCREATE) {
        app = static_cast<App *>(reinterpret_cast<CREATESTRUCTW *>(l)->lpCreateParams);
        SetWindowLongPtrW(h, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(app));
    }
    if (!app)
        return DefWindowProcW(h, m, w, l);
    switch (m) {
    case WM_PAINT: {
        PAINTSTRUCT p;
        BeginPaint(h, &p);
        app->draw();
        EndPaint(h, &p);
        return 0;
    }
    case WM_ERASEBKGND:
        return 1;
    case WM_LBUTTONDOWN:
    case WM_RBUTTONDOWN:
        app->mouse_down(GET_X_LPARAM(l), GET_Y_LPARAM(l));
        return 0;
    case WM_MOUSEMOVE:
        app->mouse_move(GET_X_LPARAM(l), GET_Y_LPARAM(l), w);
        return 0;
    case WM_LBUTTONUP:
    case WM_RBUTTONUP:
        app->mouse_up(GET_X_LPARAM(l), GET_Y_LPARAM(l), m == WM_LBUTTONUP);
        return 0;
    case WM_MOUSEWHEEL: {
        POINT p{GET_X_LPARAM(l), GET_Y_LPARAM(l)};
        ScreenToClient(h, &p);
        app->wheel(p.x, p.y, GET_WHEEL_DELTA_WPARAM(w));
        return 0;
    }
    }
    return DefWindowProcW(h, m, w, l);
}
LRESULT CALLBACK MainProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    auto app = reinterpret_cast<App *>(GetWindowLongPtrW(h, GWLP_USERDATA));
    if (m == WM_NCCREATE) {
        app = static_cast<App *>(reinterpret_cast<CREATESTRUCTW *>(l)->lpCreateParams);
        app->window = h;
        SetWindowLongPtrW(h, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(app));
    }
    if (!app)
        return DefWindowProcW(h, m, w, l);
    switch (m) {
    case WM_CREATE:
        app->create_controls();
        app->canvas = CreateWindowExW(
            0, L"PaperSSSCanvas", L"SE3 R3 and SO3 views", WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS,
            0, 0, 1, 1, h, reinterpret_cast<HMENU>(Canvas), GetModuleHandleW(nullptr), app);
        if (!app->renderer.init(app->canvas))
            return -1;
        app->layout();
        SetTimer(h, 1, 33, nullptr);
        DragAcceptFiles(h, TRUE);
        return 0;
    case WM_SIZE:
        app->layout();
        return 0;
    case WM_GETMINMAXINFO:
        reinterpret_cast<MINMAXINFO *>(l)->ptMinTrackSize = {1360, 880};
        return 0;
    case WM_COMMAND:
        app->command(LOWORD(w), HIWORD(w));
        return 0;
    case WM_HSCROLL:
        app->scroll(reinterpret_cast<HWND>(l));
        return 0;
    case WM_TIMER:
        app->timer();
        return 0;
    case SNAPSHOT_READY:
        app->receive_snapshot();
        return 0;
    case EVENT:
        app->event(std::unique_ptr<Event>(reinterpret_cast<Event *>(l)));
        return 0;
    case WM_DROPFILES: {
        auto drop = reinterpret_cast<HDROP>(w);
        wchar_t path[32768];
        if (DragQueryFileW(drop, 0, path, 32768))
            app->load(path);
        DragFinish(drop);
        return 0;
    }
    case WM_CLOSE:
        KillTimer(h, 1);
        app->close();
        DestroyWindow(h);
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(h, m, w, l);
}
} // namespace
int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, LPWSTR, int show) {
    SetProcessDPIAware();
    INITCOMMONCONTROLSEX common{sizeof(common), ICC_BAR_CLASSES};
    InitCommonControlsEx(&common);
    App app;
    int argc = 0;
    auto argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    std::filesystem::path input;
    for (int i = 1; i < argc; ++i) {
        if (std::wstring(argv[i]) == L"--self-test")
            app.selftest = true;
        else if (std::wstring(argv[i]) == L"--scene" && i + 1 < argc)
            input = argv[++i];
    }
    LocalFree(argv);
    auto root = project_root();
    std::filesystem::create_directories(root / L"runtime_logs");
    std::filesystem::create_directories(root / L"logs");
    SYSTEMTIME t;
    GetLocalTime(&t);
    std::ostringstream name;
    name << "viewer_" << t.wYear << '_' << t.wMonth << '_' << t.wDay << '_' << t.wHour << '_'
         << t.wMinute << '_' << t.wSecond << ".txt";
    app.log.open(root / L"runtime_logs" / name.str(), std::ios::binary);
    app.record("native viewer started");
    WNDCLASSEXW canvas{sizeof(canvas)};
    canvas.style = CS_OWNDC;
    canvas.lpfnWndProc = CanvasProc;
    canvas.hInstance = instance;
    canvas.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    canvas.lpszClassName = L"PaperSSSCanvas";
    RegisterClassExW(&canvas);
    WNDCLASSEXW main{sizeof(main)};
    main.lpfnWndProc = MainProc;
    main.hInstance = instance;
    main.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    main.hbrBackground = GetSysColorBrush(COLOR_BTNFACE);
    main.lpszClassName = L"PaperSSSNative";
    RegisterClassExW(&main);
    auto window = CreateWindowExW(0, main.lpszClassName, L"SE(3) SSS 研究工具",
                                  WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, CW_USEDEFAULT,
                                  CW_USEDEFAULT, 1460, 960, nullptr, nullptr, instance, &app);
    if (!window)
        return 2;
    ShowWindow(window, app.selftest ? SW_HIDE : show);
    UpdateWindow(window);
    try {
        if (app.selftest) {
            Scene scene;
            complete_preview_scene(scene);
            scene.start->position = {D("-0.5"), D("0"), D("0")};
            scene.goal->position = {D("0.5"), D("0"), D("0")};
            auto path = root / L"logs/native_smoke_scene.json";
            std::ofstream(path) << scene_document(scene);
            auto e = new Event;
            e->kind = Event::Loaded;
            e->scene = scene;
            e->geometry = std::make_shared<ObstacleGeometry>(scene);
            e->path = path;
            app.post(e);
        } else {
            if (input.empty()) {
                input = root.parent_path() / L"6DOF_Robot-main/Input/E4r0.2.json";
                if (!std::filesystem::exists(input))
                    input = root / L"tests/fixtures/exact.json";
            }
            app.load(input);
        }
    } catch (const std::exception &e) {
        app.record(e.what());
        PostMessageW(window, WM_CLOSE, 0, 0);
    }
    MSG message{};
    while (GetMessageW(&message, nullptr, 0, 0) > 0) {
        if (!IsDialogMessageW(window, &message)) {
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
    }
    return app.selftest ? app.smoke_exit : 0;
}
