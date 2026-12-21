# Logging Package: Context-Aware EventSink

## Why this change was needed

`EventSink` is process-wide (`EventSink::instance()`), and `SequentialReplayer` runs multiple ROS nodes (`slam`, `trajectory_fuser`) in the same process.

Before this change, `EventSink` had only one backend pointer.  
So whichever node called `configureEventSink(...)` last overwrote the backend used by all callbacks.

That caused:
- latency topics to be published with the wrong node identity
- logs to appear under the wrong sub-node context

## High-level change

`EventSink` remains a singleton, but now routes by **context**:
- backends are stored per context id (node name)
- pending latency events are buffered per context id
- callback code selects context using an RAII scope (`ScopedEventSinkContext`)
- `append`, `flush`, and `log` route to the backend for that active context

---

## Diagram: Before (single global backend)

```mermaid
flowchart TB
  subgraph Before["Before (single global backend)"]
    SR1["SequentialReplayer process"]
    SN1["SlamNode callback"]
    TF1["TrajectoryFusionNode callback"]
    ES1["EventSink singleton\nbackend_ (single ptr)"]
    BSLAM1["Ros2EventSinkBackend(slam)"]
    BTF1["Ros2EventSinkBackend(trajectory_fuser)"]

    SR1 --> SN1
    SR1 --> TF1
    SN1 -->|"configureEventSink(slam)"| ES1
    TF1 -->|"configureEventSink(trajectory_fuser)"| ES1
    ES1 --> BTF1
    BSLAM1 -. overwritten .-> ES1
    SN1 -->|"append/flush/log"| ES1
    TF1 -->|"append/flush/log"| ES1
    ES1 -->|"all publish/log via last configured backend"| BTF1
  end
```

## Diagram: After (context-aware routing)

```mermaid
flowchart TB
  subgraph After["After (context-aware routing)"]
    SR2["SequentialReplayer process"]
    SN2["SlamNode callback"]
    TF2["TrajectoryFusionNode callback"]

    ES2["EventSink singleton\nbackendsByContext_ map\npendingEventsByContext_ map\nthread_local contextId"]

    BSLAM2["backend['slam']"]
    BTF2["backend['trajectory_fuser']"]

    SR2 --> SN2
    SR2 --> TF2

    SN2 -->|"configureEventSink(slam)"| ES2
    TF2 -->|"configureEventSink(trajectory_fuser)"| ES2
    ES2 --> BSLAM2
    ES2 --> BTF2

    SN2 -->|"ScopedEventSinkContext('slam')"| ES2
    TF2 -->|"ScopedEventSinkContext('trajectory_fuser')"| ES2

    SN2 -->|"append/flush/log"| ES2
    TF2 -->|"append/flush/log"| ES2

    ES2 -->|"context=slam"| BSLAM2
    ES2 -->|"context=trajectory_fuser"| BTF2
  end
```

## Diagram: Callback flow

```mermaid
sequenceDiagram
  participant CB as Slam callback
  participant SEC as ScopedEventSinkContext("slam")
  participant ES as EventSink
  participant BS as Ros2EventSinkBackend(slam)

  CB->>SEC: construct (set thread-local context="slam")
  CB->>ES: append("active_estimation", event)
  CB->>ES: flush("active_estimation")
  ES->>BS: publish(identifier, events)
  CB->>ES: log(...)
  ES->>BS: log(...)
  CB-->>SEC: scope ends
  SEC->>ES: restore previous context
```

---

## What was modified

- `EventSink` now supports per-context backend registration:
  - `setBackendForContext(contextId, backend)`
- Added `ScopedEventSinkContext` RAII helper to set/restore context on the current thread.
- `configureEventSink(rclcpp::Node&)` now registers backend under `node.get_name()`.
- SLAM and Trajectory Fusion callbacks create a scoped context at callback entry.

## Design inspiration / lineage

This is a custom implementation for this codebase, not a direct port of a specific library.

It is conceptually inspired by common contextual-logging patterns:
- thread-local diagnostic context (MDC-style)
- scoped context guards (RAII) for automatic restore
- routing to per-context sinks/backends

The data model and API choices here were tailored to existing `EventSink`, `ScopedEventTimer`, and ROS2 backend integration in this repository.

---

## Usage guide

## 1) Register a backend

Single-context process (legacy/simple):

```cpp
logging::EventSink::instance().setBackend(std::move(backend));
```

Multi-context process (recommended when multiple nodes share one process):

```cpp
logging::EventSink::instance().setBackendForContext(node.get_name(), std::move(backend));
```

In `slam_ros2`, `configureEventSink(rclcpp::Node&)` already does this for you.

## 2) Set context at callback entry

At the start of each callback (or execution entrypoint), create a scoped context:

```cpp
void MyNode::callback(const Msg::SharedPtr msg) {
  logging::ScopedEventSinkContext eventSinkContext(logging::EventSink::instance(), this->get_name());
  // ... callback body ...
}
```

This ensures all nested:
- `logging::log(...)`
- `ScopedEventTimer(...)`
- `EventSink::flush(...)`

route to the backend for that node context.

## 3) Latency timing pattern

Recommended pattern per callback:

```cpp
const std::string latencyEventId{"active_estimation_my_node"};
logging::ScopedEventTimer timer(logging::EventSink::instance(), latencyEventId, "callback_name");

// work...

logging::EventSink::instance().flush(latencyEventId);
```

Notes:
- `append(...)` is done automatically by `ScopedEventTimer` on scope exit.
- `flush(...)` publishes and clears pending events for the current context + identifier.

## 4) Worker threads / async tasks

Context is thread-local. It does not automatically propagate to new threads.

If you log/append/flush from a worker thread, set context explicitly in that thread:

```cpp
std::thread worker([ctx = this->get_name()] {
  logging::ScopedEventSinkContext scoped(logging::EventSink::instance(), ctx);
  logging::log(logging::EventSeverity::kInfo, "worker message");
});
```

If you do not set context in a worker thread, calls route to the default context.

## 5) Do / don't checklist

Do:
- register backend once per node context (`setBackendForContext`)
- create `ScopedEventSinkContext` at callback entry
- flush latency identifiers at the end of each logical processing cycle

Don't:
- assume context survives across threads
- rely on registration order for routing
- forget to flush if you expect latency aggregates to be published

## 6) Typical topic naming in ROS2 backend

`Ros2EventSinkBackend` publishes latency aggregates using:

`<node_name>/latency/<identifier>`

Examples:
- `slam/latency/active_estimation`
- `trajectory_fuser/latency/active_estimation`
