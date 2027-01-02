#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace city::roadside {

struct Point {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  bool operator==(const Point&) const = default;
};

enum class Side { kLeft, kRight };

// One side of one road.
struct EdgeKey {
  std::uint64_t road = 0;
  Side side = Side::kLeft;

  bool operator==(const EdgeKey&) const = default;
};

// The line where the road ends and the plot beside it begins. It runs along the
// road, and each point knows how far along the centre line it stands.
struct EdgeLine {
  EdgeKey key{};
  std::vector<Point> points{};
  std::vector<double> along_m{};
  double road_length_m = 0.0;
  // What stands beside the road stands on this, one per point. Empty where the
  // plot is level with the edge everywhere.
  std::vector<double> plot_z{};

  bool operator==(const EdgeLine&) const = default;
};

enum class End { kStart, kEnd };

// The edge round the corner between two roads, from one road's end to the
// other's.
struct CornerLine {
  EdgeKey from{};
  End from_end = End::kEnd;
  EdgeKey to{};
  End to_end = End::kStart;
  std::vector<Point> points{};
  std::vector<double> plot_z{};

  bool operator==(const CornerLine&) const = default;
};

struct Distance {
  End from = End::kStart;
  double value_m = 0.0;

  bool operator==(const Distance&) const = default;
};

struct EdgeRange {
  EdgeKey edge{};
  Distance begin{End::kStart, 0.0};
  Distance end{End::kEnd, 0.0};

  bool operator==(const EdgeRange&) const = default;
};

enum class FenceKind { kBlock, kBlockAndMesh };

struct Fence {
  std::uint64_t id = 0;
  EdgeRange range{};
  FenceKind kind = FenceKind::kBlock;

  bool operator==(const Fence&) const = default;
};

// Something another domain owns, known here by the number it was given, that
// stands beside a road.
struct Standing {
  std::uint64_t object = 0;
  EdgeKey edge{};
  Distance at{};
  // From the edge in towards the road.
  double inset_m = 0.0;

  bool operator==(const Standing&) const = default;
};

// Where one end of a road meets a junction.
struct Mouth {
  std::uint64_t road = 0;
  End end = End::kStart;

  bool operator==(const Mouth&) const = default;
};

// What a mouth has to say to its traffic. `use` is the caller's word for it:
// here it only keeps apart what stands at the same mouth.
struct SignKey {
  Mouth mouth{};
  std::uint32_t use = 0;

  bool operator==(const SignKey&) const = default;
};

struct Spot {
  double at_m = 0.0;
  double inset_m = 0.0;
};

// The road keeps its number up to `at_m`; the rest goes on as `rest`.
struct RoadSplit {
  std::uint64_t road = 0;
  std::uint64_t rest = 0;
  double at_m = 0.0;
  double length_m = 0.0;
};

struct RoadChange {
  std::vector<RoadSplit> splits{};
  // Every road that still stands.
  std::vector<std::uint64_t> roads{};
};

struct Result {
  bool ok = false;
  std::string error{};
  std::uint64_t id = 0;
};

// The fence at a place, or the gap there when `fence` is 0.
struct Stretch {
  EdgeRange range{};
  std::uint64_t fence = 0;
};

class RoadsideState {
public:
  // One side of a road carries at most one fence at any place.
  [[nodiscard]] Result AddFence(const EdgeRange& range, FenceKind kind,
                                double road_length_m);
  [[nodiscard]] Result RemoveFence(std::uint64_t id);
  [[nodiscard]] Stretch StretchAt(EdgeKey edge, double at_m, double road_length_m) const;
  // The fence that stands at `at_m` becomes this kind, or goes away without
  // one. Where nothing stands, a new one fills the gap to its neighbours.
  [[nodiscard]] Result SetFenceAt(EdgeKey edge, double at_m, std::optional<FenceKind> kind,
                                  double road_length_m);
  // The object stands here from now on, wherever it stood before.
  [[nodiscard]] Result Stand(std::uint64_t object, EdgeKey edge, const Spot& spot,
                             double road_length_m);
  void Leave(std::uint64_t object);
  void Restore(std::vector<Standing> standings) { standings_ = std::move(standings); }
  // Whether a sign that would stand of its own accord may.
  [[nodiscard]] Result SetSignShown(const SignKey& sign, bool shown);
  void Follow(const RoadChange& change);

  [[nodiscard]] const std::vector<SignKey>& signs_down() const { return signs_down_; }
  [[nodiscard]] const std::vector<Fence>& fences() const { return fences_; }
  [[nodiscard]] const std::vector<Standing>& standings() const { return standings_; }

  [[nodiscard]] std::string Save() const;
  [[nodiscard]] Result Load(const std::string& text);

private:
  std::vector<Fence> fences_{};
  std::vector<Standing> standings_{};
  std::vector<SignKey> signs_down_{};
  std::uint64_t next_id_ = 1;
};

struct SurfacePoint {
  double along_m = 0.0;
  double up_m = 0.0;
};

struct Mesh {
  std::vector<Point> vertices{};
  std::vector<Point> normals{};
  // Along the fence and up from the top of the blocks. Five blocks to a panel,
  // so that joints meet where the panels step.
  std::vector<SurfacePoint> surface{};
  std::vector<unsigned> triangles{};
};

struct FenceMesh {
  Mesh block{};
  Mesh mesh{};
};

// What is left of a range on the road as it is now.
[[nodiscard]] EdgeLine part_of(const EdgeLine& edge, const EdgeRange& range);

// Nothing where the edge has no length.
[[nodiscard]] std::optional<Spot> spot_beside(const EdgeLine& edge, double x, double y);

// Nothing where the road no longer reaches. Where a junction has opened, the
// near side of its mouth.
[[nodiscard]] std::optional<Point> place_of(const Standing& standing, const EdgeLine& edge);

// The size of a post and the room it leaves, which only whoever owns the post
// and the kerb can say.
struct PostClearance {
  double radius_m = 0.0;
  double kerb_top_m = 0.0;
  // Kept from the carriageway where the walkway is at least `wide_walkway_m`.
  double off_carriageway_m = 0.0;
  double wide_walkway_m = 0.0;
};

// How far in from the edge a post may stand: against the plot, and either
// against the kerb of a walkway or where a gutter meets the carriageway.
[[nodiscard]] std::vector<double> post_insets(double walkway_m, double gutter_m, const PostClearance& clearance);

struct SignPlace {
  SignKey key{};
  EdgeKey edge{};
  double at_m = 0.0;
  // Read by who leaves the junction rather than by who comes to it.
  bool leaving = false;
  // Stands by this place on the edge round a corner instead of at `at_m`, with
  // the road lying towards `in`.
  std::optional<Point> corner{};
  Point in{};
  std::optional<EdgeKey> beyond{};
  // A mirror: who looks into it, and what each of its glasses has to show them.
  std::optional<Point> read_from{};
  std::vector<Point> shows{};
  // Where a post of someone else stands near: 0 to hang on it, or how far
  // beside it to stand.
  double beside_m = 0.0;
};

struct SignRules {
  PostClearance clearance{};
  // How far along the edge a post of someone else is near, and round a corner.
  double reach_m = 0.0;
  double corner_reach_m = 0.0;
  // Two signs this close stand on one post.
  double share_m = 0.0;
  // Left free on either side of where nothing may stand, and how far a post of
  // its own goes along the edge to find such a place.
  double off_way_m = 0.0;
  double shift_m = 0.0;
};

struct RoadSign {
  SignKey key{};
  EdgeKey edge{};
  // The foot of what carries it.
  Point at{};
  // The way the traffic it speaks to comes, level.
  Point toward{};
  // The way from the road to the plot, level.
  Point outward{};
  // The way each of its glasses faces, level.
  std::vector<Point> glasses{};
  // What carries it, 0 for a post of its own.
  std::uint64_t object = 0;
  // Not on the paving of the road.
  bool on_plot = false;

  bool operator==(const RoadSign&) const = default;
};

// Something its owner has put up, and where it stands now.
struct Post {
  std::uint64_t object = 0;
  Point at{};

  bool operator==(const Post&) const = default;
};

struct PostEdge {
  EdgeLine line{};
  double walkway_m = 0.0;
  // 0 where there is none, or no room to stand beyond it.
  double gutter_m = 0.0;
  // How far below the edge the paving meets it.
  double gutter_low_m = 0.0;
  // Along the road, where nothing may stand.
  std::vector<std::pair<double, double>> kept_clear{};
};

struct PostRules {
  PostClearance clearance{};
  // A post this far outside the edge still belongs to the road.
  double outside_m = 0.0;
  // A new post this near a usual line is set on it.
  double draw_in_m = 0.0;
};

// Where the owner's own history stands. Steps are counted from the first ever
// made, `oldest` being the first the owner still keeps. `travelled` grows with
// each undo and redo, `loaded` with each state read in whole.
struct OwnerStep {
  std::size_t at = 0;
  std::size_t oldest = 0;
  std::uint64_t travelled = 0;
  std::uint64_t loaded = 0;
};

// What stood where at each step of the owner's history. Where a post is now
// cannot tell a move the owner took back from a road that has moved since.
class PostHistory {
public:
  // Takes in what the owner did since the last call, and returns the posts that
  // belong elsewhere.
  [[nodiscard]] std::vector<Post> Settle(RoadsideState& state, const OwnerStep& step,
                                         const std::vector<Post>& posts,
                                         const std::vector<PostEdge>& edges,
                                         const PostRules& rules);
  // The posts as they stand once the owner has moved those it could.
  void Keep(const RoadsideState& state, const std::vector<Post>& posts);
  void Follow(const RoadChange& change);
  // An edit of the roads is taken back: `state` is as it was before the edit.
  // `after` has what stood right after it, and `now` what stands at present.
  void Return(RoadsideState& state, const std::vector<Standing>& after, const std::vector<Standing>& now);
  void Restart() { *this = {}; }

private:
  struct KeptPost {
    Post post{};
    std::optional<Standing> standing{};

    bool operator==(const KeptPost&) const = default;
  };
  // Steps share those in which nothing differs, as few of them change at a step.
  static constexpr std::size_t kTogether = 64;
  using Together = std::shared_ptr<const std::vector<KeptPost>>;
  using Step = std::vector<Together>;

  void change_kept(const std::function<std::optional<Standing>(const KeptPost&)>& standing_of);

  std::vector<Step> steps_{};
  std::optional<OwnerStep> last_{};
};

// One edge of the road a row of posts follows.
struct RowEdge {
  PostEdge edge{};
  // Whether the row walks the way the road runs.
  bool forward = true;
  // Whether other roads join where the row walks off this edge.
  bool roads_join_after = false;
};

struct RowRules {
  PostClearance clearance{};
  double spacing_m = 0.0;
  double off_corner_m = 0.0;
  // How far the line between two posts may lie from the edge.
  double bow_m = 0.0;
  double uneven_m = 0.0;
  double closest_m = 0.0;
  // Along the road from any post on its other side.
  double off_facing_m = 0.0;
};

// Where a row of posts stands, in the order walked. `facing` are posts of these
// same roads, and `others` all there are. One post stands as near as it can to
// `awaited`, where a line comes in that only a post can hold.
[[nodiscard]] std::vector<Point> plan_row(const std::vector<RowEdge>& edges, const RowRules& rules,
                                          const std::vector<Point>& facing = {},
                                          const std::vector<Point>& others = {},
                                          const std::optional<Point>& awaited = std::nullopt);

// A wire between two things that hold it.
struct Line {
  Post a{};
  Post b{};
};

struct RowPart {
  std::vector<Point> posts{};
  // What each end looks towards, level. Nothing where the row simply ends.
  std::optional<Point> before{};
  std::optional<Point> after{};
};

// A row is parted where it would cross a wire, so that both parts can join it.
[[nodiscard]] std::vector<RowPart> part_where_crossed(RowPart row, const std::vector<Line>& lines);

struct JoinRules {
  double reach_m = 0.0;
  // Something this near the crossing holds the branch.
  double held_m = 0.0;
  // How much of the way to a post must lead ahead where nothing is crossed.
  double ahead = 0.5;
};

struct Join {
  Point at{};
  // What it joins, or nothing for a place part way along `line`.
  std::optional<std::uint64_t> object{};
  std::size_t line = 0;
};

// How far a wire hangs over what lies beyond the edges of the roads, past the
// strip along them where nothing is built. `from` stands on a road.
[[nodiscard]] double over_land_m(const Point& from, const Point& to, const std::vector<std::vector<Point>>& edges);

// Keeps off the land beyond the edges of the roads where it can.
[[nodiscard]] std::optional<Join> join_ahead(const Point& from, const Point& toward,
                                             const std::vector<Line>& lines,
                                             const std::vector<Post>& holders,
                                             const std::vector<std::vector<Point>>& edges,
                                             const JoinRules& rules);

// Lets an end of a part go where a post it would join already stands beside it.
void share_posts(RowPart& part, const std::vector<Post>& holders, const std::vector<std::vector<Point>>& edges,
                 double within_m);

// How many wires of a part leave the road, and how many of its posts crowd another.
[[nodiscard]] std::size_t faults_of(const RowPart& part, const std::vector<Post>& holders,
                                    const std::vector<std::vector<Point>>& edges, double closest_m);

// The signs that stand of their own accord.
[[nodiscard]] std::vector<RoadSign> derive_signs(const RoadsideState& state, const std::vector<SignPlace>& places,
                                                 const std::vector<PostEdge>& edges, const SignRules& rules);

// Empty where the road has become too short for the fence.
[[nodiscard]] FenceMesh derive_fence(const Fence& fence, const EdgeLine& edge);

// The kind that runs on round the corner, if both sides bring it there.
[[nodiscard]] std::optional<FenceKind>
corner_fence_kind(const std::vector<Fence>& fences, const CornerLine& corner);

[[nodiscard]] FenceMesh derive_corner_fence(FenceKind kind,
                                            const CornerLine& corner);

} // namespace city::roadside
