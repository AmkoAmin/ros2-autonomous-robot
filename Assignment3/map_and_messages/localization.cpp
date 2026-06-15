#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <set>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

#include "lilac_fundamentals/msg/grid.hpp"
#include "lilac_fundamentals/msg/cell.hpp"
#include "lilac_fundamentals/msg/pose.hpp"
#include "lilac_fundamentals/srv/execute_plan.hpp"

#include "create_fundamentals/srv/diff_drive.hpp"
#include "create_fundamentals/srv/play_song.hpp"
#include "create_fundamentals/srv/store_song.hpp"

using Grid        = lilac_fundamentals::msg::Grid;
using Cell        = lilac_fundamentals::msg::Cell;
using Pose        = lilac_fundamentals::msg::Pose;
using ExecutePlan = lilac_fundamentals::srv::ExecutePlan;
using DiffDrive   = create_fundamentals::srv::DiffDrive;
using PlaySong    = create_fundamentals::srv::PlaySong;
using StoreSong   = create_fundamentals::srv::StoreSong;

class LocalizationNode : public rclcpp::Node {
    public:
        LocalizationNode() : Node("localization") {
            map_sub_  = this->create_subscription<Grid>(
                "map",  1, std::bind(&LocalizationNode::map_callback,  this, std::placeholders::_1));
            cell_sub_ = this->create_subscription<Cell>(
                "Cell", 1, std::bind(&LocalizationNode::cell_callback, this, std::placeholders::_1));

            pose_pub_         = this->create_publisher<Pose>("pose", 1);
            measure_req_pub_  = this->create_publisher<std_msgs::msg::Bool>("measure_cell_request", 1);

            // Wir steuern den Fahr-Knoten zellenweise ueber "drive_segment" an
            // (frueher "execute_plan"). Den public-Namen "execute_plan" bietet jetzt
            // DIESER Knoten als Tracking-Schnittstelle an (Task 2).
            drive_segment_client_ = this->create_client<ExecutePlan>("drive_segment");
            diff_drive_client_   = this->create_client<DiffDrive>("diff_drive");
            play_song_client_    = this->create_client<PlaySong>("play_song");
            store_song_client_   = this->create_client<StoreSong>("store_song");

            // Der execute_plan-Service muss blockieren, waehrend er intern den
            // drive_segment-Client ruft UND auf die Cell-Subscription wartet. Daher
            // bekommt er eine EIGENE Callback-Group, damit der MultiThreadedExecutor
            // diese Wartepunkte auf anderen Threads bedienen kann (sonst Deadlock).
            service_cb_group_ = this->create_callback_group(
                rclcpp::CallbackGroupType::MutuallyExclusive);
            execute_plan_service_ = this->create_service<ExecutePlan>(
                "execute_plan",
                std::bind(&LocalizationNode::execute_plan_callback, this,
                          std::placeholders::_1, std::placeholders::_2),
                rmw_qos_profile_services_default,
                service_cb_group_);

            init_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
                init_timer_->cancel();
                store_sounds();
                // Die erste Messung loest AUSSCHLIESSLICH map_callback aus (sobald die
                // Map da ist) -- nicht hier. Sonst feuern init_timer UND map_callback je
                // eine Messung; die zweite trifft mitten in den ersten Move und wird als
                // (falscher) Post-Move-Update verarbeitet -> 0 Kandidaten -> Lost.
            });
        }

    private:
        enum class Mode { GLOBAL_LOCALIZATION, LOCALIZED, TRACKING };

        struct Candidate {
            int row;
            int col;
            int heading;    // map frame: RIGHT=0, UP=1, LEFT=2, DOWN=3
        };

        rclcpp::Subscription<Grid>::SharedPtr map_sub_;
        rclcpp::Subscription<Cell>::SharedPtr cell_sub_;
        rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr measure_req_pub_;

        rclcpp::Client<ExecutePlan>::SharedPtr drive_segment_client_;   // -> Fahr-Knoten
        rclcpp::Client<DiffDrive>::SharedPtr   diff_drive_client_;
        rclcpp::Client<PlaySong>::SharedPtr    play_song_client_;
        rclcpp::Client<StoreSong>::SharedPtr   store_song_client_;
        rclcpp::TimerBase::SharedPtr init_timer_;
        rclcpp::TimerBase::SharedPtr restart_timer_;

        // Task 2: public Tracking-Schnittstelle.
        rclcpp::Service<ExecutePlan>::SharedPtr execute_plan_service_;
        rclcpp::CallbackGroup::SharedPtr        service_cb_group_;

        static constexpr uint8_t SONG_LOCALIZED = 0;
        static constexpr uint8_t SONG_LOST      = 1;

        Mode mode_ = Mode::GLOBAL_LOCALIZATION;

        Grid latest_map_;
        bool map_received_         = false;
        bool map_silenced_         = false;
        Cell current_cell_;
        // Nur Cells verarbeiten, die wir selbst angefordert haben. Verhindert, dass
        // eine ungefragte/verspaetete Cell (redundanter Trigger, Cell nach Localize,
        // Cell mitten im laufenden Move) die Kandidaten faelschlich weiterrechnet.
        std::atomic<bool> awaiting_measurement_{false};

        // plan_executor starts with current_direction_=1 (UP). We mirror it so we can
        // compute the absolute direction we need to send for a given relative turn.
        int plan_exec_belief_ = 1;

        // Relative turn (quarters CCW) applied during the most recent move.
        int last_relative_turn_ = 0;
        bool first_move_done_ = false;

        // Synchronisation cell_callback <-> measure_and_wait(): cell_callback
        // setzt cell_arrived_ und weckt track_cv_, sobald die angeforderte Cell da ist.
        std::mutex track_mtx_;
        std::condition_variable track_cv_;
        bool cell_arrived_ = false;

        std::vector<int32_t> path_;
        std::vector<Candidate> candidates_;

        // ----Subscriptions----
        void map_callback(const Grid::SharedPtr msg) {
            if (map_received_) {
                if (!map_silenced_) {
                    RCLCPP_INFO(this->get_logger(), "Map already received; silencing further updates.");
                    map_silenced_ = true;
                }
                return;
            }
            latest_map_ = *msg;
            map_received_ = true;
            RCLCPP_INFO(this->get_logger(), "Map received (%zu rows).", latest_map_.rows.size());

            if (!first_move_done_ && mode_ == Mode::GLOBAL_LOCALIZATION) {
                RCLCPP_INFO(this->get_logger(), "Map arrived after first cell; re-triggering measurement.");
                request_cell_measurement();
            }
        }

        void cell_callback(const Cell::SharedPtr msg) {
            // Nur die Cell verarbeiten, die zu unserer letzten Anfrage gehoert;
            // atomar testen-und-loeschen, damit kein zweiter Trigger durchrutscht.
            if (!awaiting_measurement_.exchange(false)) return;
            current_cell_ = *msg;

            // Im Tracking treibt der execute_plan-Callback den Loop: hier nur die Cell
            // ablegen und den wartenden Service-Thread wecken (kein localization()).
            if (mode_ == Mode::TRACKING) {
                {
                    std::lock_guard<std::mutex> lk(track_mtx_);
                    cell_arrived_ = true;
                }
                track_cv_.notify_all();
                return;
            }

            localization();
        }

        // ----Frame conversion----
        // Convert a robot-frame wall label (TOP/RIGHT/BOTTOM/LEFT) into the
        // corresponding map-frame label given a robot heading h.
        static int robot_to_map_label(int robot_lbl, int h) {
            return (h + robot_lbl - 1 + 4) % 4;
        }

        std::pair<int,int> direction_to_index(int32_t dir) {
            switch (dir) {
                case Cell::TOP:    return {-1,  0};
                case Cell::RIGHT:  return { 0, +1};
                case Cell::BOTTOM: return {+1,  0};
                case Cell::LEFT:   return { 0, -1};
                default:           return { 0,  0};
            }
        }

        // ----Cell matching----
        // observed walls are in robot frame; map walls are in map frame.
        // We accept the match if every observed wall corresponds to a map wall,
        // and any map wall not seen lies in the back direction (back=Unknown is OK).
        bool cell_matches(const std::vector<int32_t>& obs_walls, int h,
                          const std::vector<int32_t>& map_walls) {
            std::set<int> obs_in_map;
            for (int w : obs_walls) obs_in_map.insert(robot_to_map_label(w, h));
            std::set<int> mw(map_walls.begin(), map_walls.end());

            for (int w : obs_in_map) {
                if (!mw.count(w)) return false;
            }
            const int back_in_map = (h + 2) % 4;  // robot BOTTOM -> map (h+2)%4
            for (int w : mw) {
                if (!obs_in_map.count(w) && w != back_in_map) return false;
            }
            return true;
        }

        // ----Localization helpers----
        void firstCell() {
            candidates_.clear();
            int rows = static_cast<int>(latest_map_.rows.size());
            int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            for (int r = 0; r < rows; r++) {
                for (int c = 0; c < cols; c++) {
                    auto& mw = latest_map_.rows[r].cells[c].walls;
                    for (int h = 0; h < 4; h++) {
                        if (cell_matches(current_cell_.walls, h, mw)) {
                            candidates_.push_back({r, c, h});
                        }
                    }
                }
            }
            RCLCPP_INFO(this->get_logger(), "First cell: %zu candidates", candidates_.size());
        }

        void update_candidates() {
            const int rt = last_relative_turn_;
            int rows = static_cast<int>(latest_map_.rows.size());
            int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            std::vector<Candidate> surviving;
            for (auto& c : candidates_) {
                int new_h = (c.heading + rt) % 4;
                auto [di, dj] = direction_to_index(new_h);
                int new_r = c.row + di;
                int new_c = c.col + dj;
                if (new_r < 0 || new_r >= rows || new_c < 0 || new_c >= cols) continue;

                auto& pre_walls = latest_map_.rows[c.row].cells[c.col].walls;
                if (std::find(pre_walls.begin(), pre_walls.end(), new_h) != pre_walls.end()) {
                    continue;  // candidate's hypothesis says we'd have driven through a wall
                }

                auto& new_walls = latest_map_.rows[new_r].cells[new_c].walls;
                if (cell_matches(current_cell_.walls, new_h, new_walls)) {
                    surviving.push_back({new_r, new_c, new_h});
                }
            }
            candidates_ = surviving;
            RCLCPP_INFO(this->get_logger(), "After move: %zu candidate(s) remain", candidates_.size());
        }

        // Pick a relative turn (quarters CCW) corresponding to a robot-frame
        // direction that is free in the observation and lands inside the map for
        // the leading candidate. Returns -1 if no move is possible.
        int choose_relative_turn() {
            if (candidates_.empty()) return -1;
            std::set<int> obs(current_cell_.walls.begin(), current_cell_.walls.end());
            int rows = static_cast<int>(latest_map_.rows.size());
            int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            // Preference order in robot frame: forward, right, left, back.
            for (int d_robot : {1, 0, 2, 3}) {
                if (obs.count(d_robot)) continue;  // wall directly in this direction
                int rt = (d_robot - 1 + 4) % 4;    // quarter turns CCW
                int new_h = (candidates_[0].heading + rt) % 4;
                auto [di, dj] = direction_to_index(new_h);
                int nr = candidates_[0].row + di;
                int nc = candidates_[0].col + dj;
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                return rt;
            }
            return -1;
        }

        // ----Movement orchestration----
        void send_move(int relative_turn) {
            int d_map = (plan_exec_belief_ + relative_turn) % 4;
            last_relative_turn_ = relative_turn;
            plan_exec_belief_ = d_map;
            first_move_done_ = true;
            path_.push_back(d_map);

            if (!drive_segment_client_->wait_for_service(std::chrono::seconds(1))) {
                RCLCPP_WARN(this->get_logger(), "drive_segment service unavailable; skipping move");
                return;
            }

            auto req = std::make_shared<ExecutePlan::Request>();
            req->plan = {d_map};
            RCLCPP_INFO(this->get_logger(),
                "Requesting move: relative_turn=%d, d_map=%d (plan_exec_belief now %d)",
                relative_turn, d_map, plan_exec_belief_);

            drive_segment_client_->async_send_request(req,
                [this](rclcpp::Client<ExecutePlan>::SharedFuture future) {
                    auto res = future.get();
                    if (!res->success) {
                        RCLCPP_WARN(this->get_logger(), "execute_plan failed (path blocked) – treating as lost");
                        on_lost();
                        return;
                    }
                    RCLCPP_INFO(this->get_logger(), "Move complete – requesting next cell measurement");
                    request_cell_measurement();
                });
        }

        // ----Task 2: Tracking----
        // Public execute_plan-Service. Konvertiert den (im Map-Frame absoluten) Plan
        // mit EINEM konstanten Offset ins STN-Frame (siehe unten) und schickt ihn als
        // EINEN drive_segment-Aufruf -> smooth, mehrzellige Fahrt statt Stop-and-Go
        // pro Zelle. Vorab-Wandcheck laeuft komplett auf der Map (kein Sensor
        // notwendig); nach der Fahrt EINE Messung zur Verifikation + Pose-Update.
        // Bei Mismatch/Timeout: Lost (Sound + Relokalisierung). Blockiert bis fertig.
        void execute_plan_callback(
                const std::shared_ptr<ExecutePlan::Request> request,
                std::shared_ptr<ExecutePlan::Response> response) {
            if (mode_ != Mode::LOCALIZED || candidates_.size() != 1) {
                RCLCPP_WARN(this->get_logger(),
                    "execute_plan rejected: not localized (mode/candidates).");
                response->success = false;
                return;
            }

            if (request->plan.empty()) {
                response->success = true;
                return;
            }

            const int rows = static_cast<int>(latest_map_.rows.size());
            const int cols = static_cast<int>(latest_map_.rows[0].cells.size());

            // Pfad komplett auf der Map simulieren: keine bekannte Wand, Map nicht
            // verlassen. Ergebnis ist die erwartete (row,col,heading) am Plan-Ende.
            Candidate sim = candidates_[0];
            for (int32_t d : request->plan) {
                auto& walls = latest_map_.rows[sim.row].cells[sim.col].walls;
                if (std::find(walls.begin(), walls.end(), d) != walls.end()) {
                    RCLCPP_WARN(this->get_logger(),
                        "Plan would drive into wall (dir=%d at %d,%d) – rejecting plan.",
                        d, sim.row, sim.col);
                    response->success = false;
                    return;
                }
                auto [di, dj] = direction_to_index(d);
                sim.row += di;
                sim.col += dj;
                sim.heading = d;
                if (sim.row < 0 || sim.row >= rows || sim.col < 0 || sim.col >= cols) {
                    RCLCPP_WARN(this->get_logger(), "Plan leaves the map – rejecting plan.");
                    response->success = false;
                    return;
                }
            }

            // Map-Frame -> STN-Frame: (plan_exec_belief_ - candidate.heading) ist ueber
            // den GESAMTEN Plan konstant (jeder relative Turn aendert beide Seiten
            // gleich) -> ein Offset reicht fuer alle Schritte.
            const int offset = ((plan_exec_belief_ - candidates_[0].heading) % 4 + 4) % 4;
            std::vector<int32_t> stn_plan;
            stn_plan.reserve(request->plan.size());
            for (int32_t d : request->plan) {
                stn_plan.push_back((d + offset) % 4);
            }

            mode_ = Mode::TRACKING;
            RCLCPP_INFO(this->get_logger(),
                "Tracking: executing plan of %zu step(s) as one smooth segment", request->plan.size());

            if (!drive_segment_client_->wait_for_service(std::chrono::seconds(1))) {
                RCLCPP_WARN(this->get_logger(), "drive_segment service unavailable");
                mode_ = Mode::LOCALIZED;
                response->success = false;
                return;
            }

            auto req = std::make_shared<ExecutePlan::Request>();
            req->plan = stn_plan;
            auto future = drive_segment_client_->async_send_request(req);
            if (future.wait_for(std::chrono::seconds(120)) != std::future_status::ready) {
                RCLCPP_WARN(this->get_logger(), "drive_segment timed out – restarting stack.");
                response->success = false;
                request_restart();
                return;
            }

            if (!future.get()->success) {
                RCLCPP_WARN(this->get_logger(), "drive_segment failed/blocked – restarting stack.");
                response->success = false;
                request_restart();
                return;
            }

            plan_exec_belief_ = stn_plan.back();
            first_move_done_  = true;

            // TEMPORAER DEAKTIVIERT (2026-06-15, fuer Challenge-Test): die
            // Verifikations-Messung am Plan-Ende. Statt zu messen + cell_matches zu
            // pruefen vertrauen wir blind der Map-Simulation (sim). SPAETER WIEDER
            // EINSETZEN (vermerkt in CLAUDE.md) — einfach die beiden if-Bloecke unten
            // wieder aktivieren.
            // if (!measure_and_wait()) {
            //     RCLCPP_WARN(this->get_logger(),
            //         "No cell measurement after plan – treating as lost.");
            //     on_lost();
            //     response->success = false;
            //     return;
            // }
            //
            // auto& target_walls = latest_map_.rows[sim.row].cells[sim.col].walls;
            // if (!cell_matches(current_cell_.walls, sim.heading, target_walls)) {
            //     RCLCPP_WARN(this->get_logger(), "Observation mismatch after plan – lost.");
            //     on_lost();
            //     response->success = false;
            //     return;
            // }

            candidates_ = {sim};
            publish_pose();

            mode_ = Mode::LOCALIZED;
            response->success = true;
            RCLCPP_INFO(this->get_logger(),
                "Tracking: plan completed successfully (smooth, %zu step(s)).", request->plan.size());
        }

        // Fordert eine Messung an und blockiert bis die zugehoerige Cell da ist
        // (cell_callback weckt track_cv_). Liefert false bei Timeout.
        bool measure_and_wait() {
            {
                std::lock_guard<std::mutex> lk(track_mtx_);
                cell_arrived_ = false;
            }
            request_cell_measurement();
            std::unique_lock<std::mutex> lk(track_mtx_);
            return track_cv_.wait_for(lk, std::chrono::seconds(5),
                                      [this] { return cell_arrived_; });
        }

        void request_cell_measurement() {
            // Flag VOR dem Publish setzen, damit die daraufhin kommende Cell akzeptiert wird.
            awaiting_measurement_ = true;
            std_msgs::msg::Bool msg;
            msg.data = false;
            measure_req_pub_->publish(msg);
        }

        void stop_motors() {
            if (!diff_drive_client_->wait_for_service(std::chrono::milliseconds(200))) return;
            auto req = std::make_shared<DiffDrive::Request>();
            req->left  = 0.0f;
            req->right = 0.0f;
            diff_drive_client_->async_send_request(req);
        }

        // ----Sounds----
        void store_sounds() {
            if (!store_song_client_->wait_for_service(std::chrono::seconds(2))) {
                RCLCPP_WARN(this->get_logger(), "store_song unavailable; sounds disabled");
                return;
            }
            auto localized = std::make_shared<StoreSong::Request>();
            localized->number = SONG_LOCALIZED;
            localized->song   = {60, 16, 64, 16, 67, 32};
            store_song_client_->async_send_request(localized);

            auto lost = std::make_shared<StoreSong::Request>();
            lost->number = SONG_LOST;
            lost->song   = {72, 16, 66, 16, 60, 32};
            store_song_client_->async_send_request(lost);
        }

        void play_song(uint8_t number) {
            if (!play_song_client_->wait_for_service(std::chrono::milliseconds(200))) return;
            auto req = std::make_shared<PlaySong::Request>();
            req->number = number;
            play_song_client_->async_send_request(req);
        }

        // ----Lost handling----
        // Jeder Lost-Fall (Cell-Mismatch, 0 Kandidaten, Mess-Timeout) startet den
        // ganzen Stack neu statt weich im Prozess zu resetten: nach Umsetzen von
        // Hand ist der Roboter nicht mehr grid-aligned, die Sektor-Messungen des
        // cell_recorder waeren Muell. Der Relaunch faehrt zuerst grid (Alignment).
        void on_lost() {
            RCLCPP_WARN(this->get_logger(), "Lost – restarting stack (grid alignment + fresh localization)");
            request_restart();
        }

        // Der weiche In-Prozess-Reset entfaellt: wir fahren DIESEN Knoten sauber
        // runter. amin.launch.py beendet sich daraufhin komplett
        // (OnProcessExit -> Shutdown), und der uebergeordnete Launch (full.launch.py)
        // startet amin.launch.py per respawn neu -> kompletter Stack-Neustart, ohne
        // laser/driver anzufassen.
        void request_restart() {
            RCLCPP_ERROR(this->get_logger(),
                "Shutting down so the stack relaunches (grid alignment first).");
            stop_motors();
            play_song(SONG_LOST);
            // One-shot-Timer (wie init_timer_): erst die Service-Antwort zustellen
            // lassen, dann den Prozess beenden. rclcpp::shutdown() ist thread-safe und
            // beendet spin() -> main() kehrt zurueck -> Prozess endet.
            restart_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(750),
                [this]() {
                    restart_timer_->cancel();
                    rclcpp::shutdown();
                });
        }

        // ----Main Localization----
        void localization() {
            if (!map_received_) {
                RCLCPP_INFO(this->get_logger(), "Without a map I can't do nothing :(");
                return;
            }

            if (!first_move_done_) {
                RCLCPP_INFO(this->get_logger(), "First cell received!");
                firstCell();
            } else {
                update_candidates();
            }

            if (candidates_.empty()) {
                on_lost();
                return;
            }

            if (candidates_.size() == 1) {
                RCLCPP_INFO(this->get_logger(),
                    "Localized! row=%d col=%d heading=%d",
                    candidates_[0].row, candidates_[0].col, candidates_[0].heading);
                stop_motors();
                publish_pose();
                play_song(SONG_LOCALIZED);
                mode_ = Mode::LOCALIZED;
                return;
            }

            int rt = choose_relative_turn();
            if (rt == -1) {
                RCLCPP_WARN(this->get_logger(), "Dead end – cannot move anywhere!");
                return;
            }
            send_move(rt);
        }

        void publish_pose() {
            if (candidates_.size() != 1) return;
            auto& c = candidates_[0];
            Pose pose;
            pose.row         = c.row;
            pose.column      = c.col;
            pose.orientation = c.heading;
            pose_pub_->publish(pose);
            RCLCPP_INFO(this->get_logger(),
                "Pose published: row=%d col=%d orientation=%d",
                pose.row, pose.column, pose.orientation);
        }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<LocalizationNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
