#pragma once
#include <cstdint>
#include <cstddef>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <vector>
#include <memory>
#include <utility>
#include <optional>
namespace paper_sss {
namespace detail {
template <class T, std::size_t block_size = 256> class PagedCache {
    std::vector<std::unique_ptr<std::optional<T>[]>> blocks_;
    std::size_t count_ = 0, allocated_ = 0;

  public:
    const T *find(std::size_t id) const {
        auto page = id / block_size;
        if (page >= blocks_.size() || !blocks_[page])
            return nullptr;
        const auto &entry = blocks_[page][id % block_size];
        return entry ? &*entry : nullptr;
    }
    const T &insert(std::size_t id, T value) {
        auto page = id / block_size;
        if (page >= blocks_.size())
            blocks_.resize(page + 1);
        if (!blocks_[page]) {
            blocks_[page] = std::make_unique<std::optional<T>[]>(block_size);
            ++allocated_;
        }
        auto &entry = blocks_[page][id % block_size];
        if (!entry)
            ++count_;
        entry = std::move(value);
        return *entry;
    }
    std::size_t size() const {
        return count_;
    }
    std::size_t bytes() const {
        return allocated_ * block_size * sizeof(std::optional<T>) +
               blocks_.capacity() * sizeof(void *);
    }
};
// Stable addresses without MSVC deque's one-allocation-per-large-element blocks.
template <class T, std::size_t block_size = 1024> class StableBlocks {
    std::vector<std::unique_ptr<T[]>> blocks_;
    std::size_t size_ = 0;

  public:
    StableBlocks() = default;
    StableBlocks(const StableBlocks &other) {
        for (const auto &item : other)
            push_back(item);
    }
    StableBlocks &operator=(const StableBlocks &other) {
        if (this != &other) {
            StableBlocks copy(other);
            *this = std::move(copy);
        }
        return *this;
    }
    StableBlocks(StableBlocks &&other) noexcept
        : blocks_(std::move(other.blocks_)), size_(std::exchange(other.size_, 0)) {}
    StableBlocks &operator=(StableBlocks &&other) noexcept {
        blocks_ = std::move(other.blocks_);
        size_ = std::exchange(other.size_, 0);
        return *this;
    }
    std::size_t size() const {
        return size_;
    }
    bool empty() const {
        return !size_;
    }
    T &operator[](std::size_t i) {
        return blocks_[i / block_size][i % block_size];
    }
    const T &operator[](std::size_t i) const {
        return blocks_[i / block_size][i % block_size];
    }
    T &at(std::size_t i) {
        if (i >= size_)
            throw std::out_of_range("stable block index");
        return (*this)[i];
    }
    const T &at(std::size_t i) const {
        if (i >= size_)
            throw std::out_of_range("stable block index");
        return (*this)[i];
    }
    void push_back(T value) {
        if (size_ % block_size == 0)
            blocks_.push_back(std::make_unique<T[]>(block_size));
        (*this)[size_++] = std::move(value);
    }
    struct const_iterator {
        const StableBlocks *owner;
        std::size_t index;
        const T &operator*() const {
            return (*owner)[index];
        }
        const_iterator &operator++() {
            ++index;
            return *this;
        }
        bool operator!=(const const_iterator &b) const {
            return index != b.index;
        }
    };
    const_iterator begin() const {
        return {this, 0};
    }
    const_iterator end() const {
        return {this, size_};
    }
};
// Children are appended contiguously. Four low bits hold count (0, 4 or 8).
class ChildRange {
    std::uint64_t packed_ = 0;

  public:
    struct iterator {
        using value_type = std::size_t;
        using difference_type = std::ptrdiff_t;
        using pointer = void;
        using reference = value_type;
        using iterator_category = std::random_access_iterator_tag;
        value_type value = 0;
        value_type operator*() const {
            return value;
        }
        value_type operator[](difference_type n) const {
            return value + n;
        }
        iterator &operator++() {
            ++value;
            return *this;
        }
        iterator operator++(int) {
            auto old = *this;
            ++*this;
            return old;
        }
        iterator &operator--() {
            --value;
            return *this;
        }
        iterator operator--(int) {
            auto old = *this;
            --*this;
            return old;
        }
        iterator &operator+=(difference_type n) {
            value += n;
            return *this;
        }
        iterator &operator-=(difference_type n) {
            value -= n;
            return *this;
        }
        friend iterator operator+(iterator i, difference_type n) {
            return i += n;
        }
        friend iterator operator+(difference_type n, iterator i) {
            return i += n;
        }
        friend iterator operator-(iterator i, difference_type n) {
            return i -= n;
        }
        friend difference_type operator-(iterator a, iterator b) {
            return difference_type(a.value) - difference_type(b.value);
        }
        friend bool operator==(iterator a, iterator b) {
            return a.value == b.value;
        }
        friend bool operator!=(iterator a, iterator b) {
            return !(a == b);
        }
        friend bool operator<(iterator a, iterator b) {
            return a.value < b.value;
        }
        friend bool operator<=(iterator a, iterator b) {
            return !(b < a);
        }
        friend bool operator>(iterator a, iterator b) {
            return b < a;
        }
        friend bool operator>=(iterator a, iterator b) {
            return !(a < b);
        }
    };
    void assign(std::size_t first, unsigned count) {
        if (first > (std::numeric_limits<std::uint64_t>::max() >> 4) || count > 8)
            throw std::runtime_error("child range capacity exceeded");
        packed_ = (std::uint64_t(first) << 4) | count;
    }
    std::size_t size() const {
        return packed_ & 15;
    }
    bool empty() const {
        return !size();
    }
    std::size_t operator[](std::size_t i) const {
        return (packed_ >> 4) + i;
    }
    std::size_t at(std::size_t i) const {
        if (i >= size())
            throw std::out_of_range("child index");
        return (*this)[i];
    }
    std::size_t front() const {
        return at(0);
    }
    std::size_t back() const {
        return at(size() - 1);
    }
    iterator begin() const {
        return {std::size_t(packed_ >> 4)};
    }
    iterator end() const {
        return {std::size_t((packed_ >> 4) + size())};
    }
    auto rbegin() const {
        return std::reverse_iterator<iterator>(end());
    }
    auto rend() const {
        return std::reverse_iterator<iterator>(begin());
    }
    operator std::vector<std::size_t>() const {
        return {begin(), end()};
    }
};
// Direct mapped, fixed upper bound. A collision evicts a hint, never a predicate.
class PrincipalCache {
    struct Entry {
        std::size_t id = std::numeric_limits<std::size_t>::max(), generation = 0, value = 0;
        int direction = -1;
    };
    static constexpr std::size_t slots = 65536;
    std::vector<Entry> entries_;
    static std::size_t index(std::size_t id, int direction) {
        std::uint64_t x = std::uint64_t(id) * 0x9e3779b97f4a7c15ULL + unsigned(direction);
        x ^= x >> 30;
        x *= 0xbf58476d1ce4e5b9ULL;
        x ^= x >> 27;
        return std::size_t(x) & (slots - 1);
    }

  public:
    bool get(std::size_t id, int direction, std::size_t generation, std::size_t &value) const {
        if (entries_.empty())
            return false;
        const auto &e = entries_[index(id, direction)];
        if (e.id != id || e.direction != direction || e.generation != generation)
            return false;
        value = e.value;
        return true;
    }
    void put(std::size_t id, int direction, std::size_t generation, std::size_t value) {
        if (entries_.empty())
            entries_.resize(slots);
        entries_[index(id, direction)] = {id, generation, value, direction};
    }
    std::size_t bytes() const {
        return entries_.capacity() * sizeof(Entry);
    }
};
struct NodePairHash {
    std::size_t operator()(const std::pair<std::size_t, std::size_t> &p) const noexcept {
        return p.first * std::size_t(0x9e3779b97f4a7c15ULL) ^
               (p.second + std::size_t(0x517cc1b727220a95ULL) + (p.first << 6) + (p.first >> 2));
    }
};
} // namespace detail
} // namespace paper_sss
