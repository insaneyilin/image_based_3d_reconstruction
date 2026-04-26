#include "ibmr/sfm/build_tracks.hpp"

#include <map>
#include <sstream>
#include <utility>

namespace ibmr {
namespace sfm {

namespace {

struct UfNode {
  int parent = -1;
  int rank = 0;
};

int FindParent(std::vector<UfNode>* uf, int x) {
  int p = (*uf)[static_cast<size_t>(x)].parent;
  if (p == x) {
    return x;
  }
  const int r = FindParent(uf, p);
  (*uf)[static_cast<size_t>(x)].parent = r;
  return r;
}

void UnionNodes(std::vector<UfNode>* uf, int a, int b) {
  int ra = FindParent(uf, a);
  int rb = FindParent(uf, b);
  if (ra == rb) {
    return;
  }
  if ((*uf)[static_cast<size_t>(ra)].rank < (*uf)[static_cast<size_t>(rb)].rank) {
    std::swap(ra, rb);
  }
  (*uf)[static_cast<size_t>(rb)].parent = ra;
  if ((*uf)[static_cast<size_t>(ra)].rank == (*uf)[static_cast<size_t>(rb)].rank) {
    ++(*uf)[static_cast<size_t>(ra)].rank;
  }
}

using ViewFeat = std::pair<int, int>;

}  // namespace

void BuildTracksFromPairwiseMatches(const std::vector<PairwiseMatches>& pairs,
                                    const int min_observations_per_track,
                                    std::vector<Track>* out_tracks,
                                    std::string* diagnostic_message) {
  if (out_tracks == nullptr) {
    return;
  }
  out_tracks->clear();
  if (diagnostic_message != nullptr) {
    diagnostic_message->clear();
  }

  std::map<ViewFeat, int> key_to_node;
  std::map<ViewFeat, Eigen::Vector2d> key_uv;
  std::vector<UfNode> uf;

  auto get_or_create = [&](int view, int feat, const Eigen::Vector2d& uv) {
    const ViewFeat key{view, feat};
    auto it = key_to_node.find(key);
    if (it != key_to_node.end()) {
      return it->second;
    }
    const int id = static_cast<int>(uf.size());
    uf.push_back(UfNode{id, 0});
    key_to_node[key] = id;
    key_uv[key] = uv;
    return id;
  };

  for (const auto& block : pairs) {
    const size_t n = block.feature_index_a.size();
    if (n != block.feature_index_b.size() || n != block.uv_a.size() ||
        n != block.uv_b.size()) {
      if (diagnostic_message != nullptr) {
        *diagnostic_message =
            "PairwiseMatches size mismatch between index and UV arrays.";
      }
      return;
    }
    for (size_t i = 0; i < n; ++i) {
      const int na =
          get_or_create(block.view_a, block.feature_index_a[i], block.uv_a[i]);
      const int nb =
          get_or_create(block.view_b, block.feature_index_b[i], block.uv_b[i]);
      UnionNodes(&uf, na, nb);
    }
  }

  std::map<int, std::vector<ViewFeat>> root_to_keys;
  for (const auto& kv : key_to_node) {
    const int root = FindParent(&uf, kv.second);
    root_to_keys[root].push_back(kv.first);
  }

  int dropped_conflict = 0;
  for (auto& rk : root_to_keys) {
    (void)rk.first;
    std::vector<ViewFeat>& keys = rk.second;
    std::map<int, std::vector<int>> view_to_feats;
    for (const ViewFeat& vf : keys) {
      const int v = vf.first;
      const int f = vf.second;
      view_to_feats[v].push_back(f);
    }
    bool has_conflict = false;
    for (const auto& kv : view_to_feats) {
      if (kv.second.size() > 1) {
        has_conflict = true;
        break;
      }
    }
    if (has_conflict) {
      ++dropped_conflict;
      continue;
    }
    Track tr;
    for (const auto& kv : view_to_feats) {
      const int view = kv.first;
      const int feat = kv.second.front();
      const ViewFeat vf(view, feat);
      Observation o;
      o.view_id = view;
      o.feature_index = feat;
      auto itu = key_uv.find(vf);
      if (itu == key_uv.end()) {
        ++dropped_conflict;
        tr.observations.clear();
        break;
      }
      o.uv = itu->second;
      tr.observations.push_back(o);
    }
    if (static_cast<int>(tr.observations.size()) >= min_observations_per_track) {
      out_tracks->push_back(std::move(tr));
    }
  }

  if (diagnostic_message != nullptr) {
    std::ostringstream oss;
    oss << "Built " << out_tracks->size()
        << " tracks; dropped conflicted/invalid components: " << dropped_conflict
        << ".";
    *diagnostic_message = oss.str();
  }
}

}  // namespace sfm
}  // namespace ibmr
