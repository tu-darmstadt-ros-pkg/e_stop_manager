# **E-Stop Manager**

The **E-Stop Manager** unifies multiple emergency-stop (E-stop) sources into consistent, aggregated E-stop states.
It supports two types of E-stop sources:

### **1. Tracked E-Stop Sources**

* The manager **subscribes** to a topic published by the source.
* The E-stop state is fully determined by the incoming `std_msgs/Bool` message.
* Topic name: ```  ~/<e_stop_name>  ``` (can be remapped in the launch file).



### **2. Managed E-Stop Sources**

* These do **not** publish a topic themselves.
* The manager **hosts** the topic (publishes the current value) on ```~/<e_stop_name> ```.
* External components can update the state via the service: ```/e_stop_manager/set_e_stop ```



Both types of sources are combined into aggregated E-stop groups (e.g. *hardware*, *software*) and into a single combined E-stop list message.

---

# **Published Topics**

### **1. Aggregated E-Stop States (per group)**

Each aggregated group is published as a `std_msgs/Bool`:

```
<node_name>/aggregated_state/<aggregated_e_stop_name>    # e.g. /e_stop_manager/aggregated_state/emergency_stop_hardware
```

Notes:

- `aggregated_topic` in the config is a logical group name, not a full topic. Any `/` are stripped, `-` becomes `_`, and other invalid characters become `_`.
- A special aggregated state `overall` is always added and is `true` if any configured E-stop is active.

### **2. Complete E-Stop Status (all sources + all aggregates)**

```
<node_name>/e_stop_list   (e_stop_manager_msgs/EStopList)
```

The message contains:

* `names[]` — names of all individual E-stop sources
* `values[]` — their current states
* `aggregated_names[]` — names of all aggregated groups
* `aggregated_values[]` — current aggregated states
* All publishers and subscribers (tracked, managed, aggregated, list) use reliable + transient local QoS for latched, reliable delivery.
* Aggregated topic names are sanitized to valid ROS topic fragments (slashes removed, `-` becomes `_`). Invalid e-stop source names are rejected at startup.

---

# **Service API: Setting Managed E-Stops**

Managed E-stop sources can be updated via:

```
/e_stop_manager/set_e_stop
```

### **Request**

| Field   | Type   | Description                            |
| ------- | ------ | -------------------------------------- |
| `name`  | string | E-stop name (must exist in the config) |
| `value` | bool   | `true` = activated, `false` = released |

### **Response**

| Field    | Type | Description      |
| -------- | ---- | ---------------- |
| `result` | int8 | Operation result |

### **Result Constants**

| Name                 | Value | Meaning             |
| -------------------- | ----- | ------------------- |
| `SUCCESS`            | 0     | Update accepted     |
| `FAILURE`            | 1     | Update rejected (e.g. tracked E-stop via service) |
| `INVALID_ESTOP_NAME` | 2     | Unknown E-stop name |

---

# **Configuration**

All configuration is provided via ROS parameters.

### **Required parameters**

#### **`e_stop_names`**

List of all E-stop source names.

#### **`e_stop_config` (per source)**

Each source must specify:

| Field              | Type   | Meaning                                                  |
| ------------------ | ------ | -------------------------------------------------------- |
| `aggregated_topic` | string | The group this source belongs to                         |
| `tracked_topic`    | bool   | `true`: subscribe to `~/<name>`; `false`: managed source |
| `initial_value`    | bool   | Startup state                                            |

All aggregated groups are derived from the `aggregated_topic` values in `e_stop_config`, so no separate list is needed.

### **Optional parameters**

| Parameter            | Type   | Default | Meaning |
| -------------------- | ------ | ------- | ------- |
| `publisher_grace_ms` | int    | `0`     | Publisher grace for tracked sources, see below. `0` disables it, other values must be at least 100. |
| `managed_state_file` | string | `""`    | File that keeps the managed e-stop states across a restart of the node, see below. Empty disables it. |

#### **Publisher grace**

With `publisher_grace_ms` set, a tracked source that had a publisher or a message counts as triggered once it has had no publisher for longer than the grace since its last message or the last time a publisher was counted (checked every 100 ms). It stays triggered until a message releases it again. This catches a source whose node died while its last latched value said released.

* A source that never had a publisher keeps its `initial_value`, so the robot can start without every source present.
* A one shot release from a publisher that leaves right away lasts only for the grace.
* The grace keeps a latched message that arrives before its publisher is counted.
* The source stays released while any publisher on its topic remains.
* A crashed publisher counts as gone only once the middleware drops it, which on Cyclone DDS takes its lease duration (10 s by default) on top of the grace.

#### **Managed state file**

With `managed_state_file` set, every change of a managed source is written to the file and read back when the node starts. A respawned node therefore keeps an e-stop that an operator engaged through `~/set_e_stop`.

* Put the file on a tmpfs such as `/tmp`, so a reboot starts with the `initial_value`s again.
* Entries for sources that are no longer configured are ignored, missing ones keep their `initial_value`.
* A file that exists but cannot be read engages all managed sources.

---

# **Example Configuration**

```yaml
e_stop_manager:
  ros__parameters:
    e_stop_names: ["hard_remote_e_stop", "soft_remote_e_stop", "big_red_button_e_stop", "ui_e_stop"]

    e_stop_config:
      hard_remote_e_stop:
        aggregated_topic: "emergency_stop_hardware"
        tracked_topic: true          # subscribes to ~/<name>
        initial_value: false

      soft_remote_e_stop:
        aggregated_topic: "emergency_stop_hardware"
        tracked_topic: true
        initial_value: false

      big_red_button_e_stop:
        aggregated_topic: "emergency_stop_software"
        tracked_topic: true
        initial_value: false

      ui_e_stop:
        aggregated_topic: "emergency_stop_software"
        tracked_topic: false         # managed source
        initial_value: false
```
