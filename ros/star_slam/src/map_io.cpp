#include "star_slam/map_io.h"

#include <sys/stat.h>

#include <cerrno>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>

#include <pcl/io/pcd_io.h>

namespace star_slam {

namespace {

bool make_dir(const std::string &d, std::string *err) {
  if (mkdir(d.c_str(), 0755) == 0 || errno == EEXIST) return true;
  *err = "cannot create " + d + ": " + std::strerror(errno);
  return false;
}

void write_pose(std::ostream &f, const Pose &T) {
  const Eigen::Quaterniond q(T.linear());
  const Eigen::Vector3d &p = T.translation();
  f << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w();
}

bool read_pose(std::istream &f, Pose *T) {
  double x, y, z, qx, qy, qz, qw;
  if (!(f >> x >> y >> z >> qx >> qy >> qz >> qw)) return false;
  *T = make_pose(Eigen::Quaterniond(qw, qx, qy, qz), Eigen::Vector3d(x, y, z));
  return true;
}

void write_vec(std::ostream &f, const Eigen::Vector3d &v) {
  f << '[' << v.x() << ", " << v.y() << ", " << v.z() << ']';
}

std::string cloud_path(const std::string &dir, int id) {
  std::ostringstream s;
  s << dir << "/clouds/" << std::setw(6) << std::setfill('0') << id << ".pcd";
  return s.str();
}

// The few numbers load_map needs back from map.json, found by key (the file is written above,
// so a full JSON parser is not needed).
bool json_number(const std::string &js, const std::string &key, double *v) {
  const size_t k = js.find("\"" + key + "\":");
  if (k == std::string::npos) return false;
  std::istringstream s(js.substr(k + key.size() + 3));
  return static_cast<bool>(s >> *v);
}

bool json_word(const std::string &js, const std::string &key, std::string *v) {
  const std::string head = "\"" + key + "\": \"";
  const size_t k = js.find(head);
  if (k == std::string::npos) return false;
  *v = js.substr(k + head.size(), js.find('"', k + head.size()) - k - head.size());
  return true;
}

bool json_vec(const std::string &js, const std::string &key, Eigen::Vector3d *v) {
  const size_t k = js.find("\"" + key + "\": [");
  if (k == std::string::npos) return false;
  std::string rest = js.substr(k + key.size() + 5);
  for (char &c : rest)
    if (c == ',' || c == ']') c = ' ';
  std::istringstream s(rest);
  return static_cast<bool>(s >> v->x() >> v->y() >> v->z());
}

}  // namespace

bool save_map(const std::string &dir, const PriorMap &map, std::string *err) {
  if (!make_dir(dir, err) || !make_dir(dir + "/clouds", err)) return false;
  const Gravity &g = map.gravity;
  std::ofstream js(dir + "/map.json");
  js << std::setprecision(17);
  js << "{\n  \"format\": \"star_slam map\",\n  \"version\": 1,\n"
     << "  \"frame\": \"FAST-LIO2 world frame of the mapping run after pose-graph optimisation (IMU frame at "
        "start-up, not levelled)\",\n"
     << "  \"body\": \"IMU\",\n"
     << "  \"keyframes\": " << map.keyframes.size() << ",\n"
     << "  \"edges\": " << map.edges.size() << ",\n"
     << "  \"keyframe_voxel\": " << map.keyframe_voxel << ",\n"
     << "  \"failure\": \"" << map.failure << "\",\n"
     << "  \"failure_time\": " << map.failure_time << ",\n"
     << "  \"gravity_down\": ";
  write_vec(js, g.down);
  js << ",\n  \"gravity_samples\": " << g.samples << ",\n  \"gravity_mean_norm\": " << g.mean_norm
     << ",\n  \"gravity_down_init\": ";
  write_vec(js, g.down_init);
  js << ",\n  \"gravity_init_samples\": " << g.init_samples << "\n}\n";

  std::ofstream fk(dir + "/keyframes.txt");
  fk << "# id t points x y z qx qy qz qw   (map_T_body; cloud in clouds/<id>.pcd, body frame)\n"
     << std::setprecision(17);
  for (const MapKeyframe &k : map.keyframes) {
    fk << k.id << ' ' << k.t << ' ' << (k.cloud ? k.cloud->size() : 0) << ' ';
    write_pose(fk, k.pose);
    fk << '\n';
    if (k.cloud && !k.cloud->empty() && pcl::io::savePCDFileBinary(cloud_path(dir, k.id), *k.cloud) != 0) {
      *err = "cannot write " + cloud_path(dir, k.id);
      return false;
    }
  }
  std::ofstream fg(dir + "/graph.txt");
  fg << "# type from to | from_T_to x y z qx qy qz qw | sigma_rot [rad] sigma_trans [m]\n" << std::setprecision(17);
  for (const MapEdge &e : map.edges) {
    fg << (e.loop ? "loop" : "odom") << ' ' << e.from << ' ' << e.to << ' ';
    write_pose(fg, e.from_T_to);
    fg << ' ' << e.sigma_rot << ' ' << e.sigma_trans << '\n';
  }
  if (!js || !fk || !fg) {
    *err = "write error in " + dir;
    return false;
  }
  return true;
}

bool load_map(const std::string &dir, PriorMap *map, std::string *err) {
  *map = PriorMap();
  std::ifstream js(dir + "/map.json");
  if (!js) {
    *err = "no " + dir + "/map.json";
    return false;
  }
  const std::string j((std::istreambuf_iterator<char>(js)), std::istreambuf_iterator<char>());
  double version = 0, n = -1, v = 0;
  if (!json_number(j, "version", &version) || version != 1 || !json_number(j, "keyframes", &n)) {
    *err = dir + "/map.json: not a version 1 star_slam map";
    return false;
  }
  json_number(j, "keyframe_voxel", &map->keyframe_voxel);
  json_word(j, "failure", &map->failure);  // not in maps from before 2026-12-25
  json_number(j, "failure_time", &map->failure_time);
  json_vec(j, "gravity_down", &map->gravity.down);
  json_vec(j, "gravity_down_init", &map->gravity.down_init);
  if (json_number(j, "gravity_samples", &v)) map->gravity.samples = v;
  if (json_number(j, "gravity_init_samples", &v)) map->gravity.init_samples = v;
  json_number(j, "gravity_mean_norm", &map->gravity.mean_norm);

  std::ifstream fk(dir + "/keyframes.txt");
  std::string line;
  while (std::getline(fk, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream s(line);
    MapKeyframe k;
    size_t points;
    if (!(s >> k.id >> k.t >> points) || !read_pose(s, &k.pose)) {
      *err = dir + "/keyframes.txt: bad line '" + line + "'";
      return false;
    }
    k.cloud.reset(new Cloud);
    if (points > 0 && pcl::io::loadPCDFile(cloud_path(dir, k.id), *k.cloud) != 0) {
      *err = "cannot read " + cloud_path(dir, k.id);
      return false;
    }
    if (k.cloud->size() != points) {
      *err = cloud_path(dir, k.id) + ": point count differs from keyframes.txt";
      return false;
    }
    map->keyframes.push_back(k);
  }
  if ((double)map->keyframes.size() != n) {
    *err = dir + ": map.json says " + std::to_string((long)n) + " keyframes, keyframes.txt has " +
           std::to_string(map->keyframes.size());
    return false;
  }
  std::ifstream fg(dir + "/graph.txt");
  while (std::getline(fg, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream s(line);
    std::string type;
    MapEdge e;
    if (!(s >> type >> e.from >> e.to) || !read_pose(s, &e.from_T_to) || !(s >> e.sigma_rot >> e.sigma_trans)) {
      *err = dir + "/graph.txt: bad line '" + line + "'";
      return false;
    }
    e.loop = type == "loop";
    map->edges.push_back(e);
  }
  return true;
}

void GravityEstimator::add_imu(double t, const Eigen::Vector3d &acc) {
  if (init_count_ < init_n_) {
    init_sum_ += acc;
    ++init_count_;
  }
  if (have_pose_ && t >= t0_) pending_.push_back({t, acc});
}

void GravityEstimator::add_pose(double t, const Eigen::Quaterniond &q) {
  if (!have_pose_) {
    have_pose_ = true;
    q_first_ = q;
    t0_ = t;
    q0_ = q;
    pending_.clear();
    return;
  }
  if (t <= t0_) return;
  size_t i = 0;
  for (; i < pending_.size() && pending_[i].t <= t; ++i) {
    const double a = (pending_[i].t - t0_) / (t - t0_);
    sum_ += q0_.slerp(a, q) * pending_[i].acc;
    ++count_;
  }
  pending_.erase(pending_.begin(), pending_.begin() + i);
  t0_ = t;
  q0_ = q;
}

Gravity GravityEstimator::result() const {
  Gravity g;
  g.samples = count_;
  if (count_ > 0) {
    const Eigen::Vector3d m = sum_ / count_;
    g.mean_norm = m.norm();
    if (g.mean_norm > 0) g.down = -m / g.mean_norm;
  }
  g.init_samples = init_count_;
  if (init_count_ > 0 && init_sum_.norm() > 0) g.down_init = -(q_first_ * init_sum_).normalized();
  return g;
}

}  // namespace star_slam
