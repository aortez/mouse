//! Organizable workbench inspector card layout: column assignment, ordering,
//! per-card fold state, reset, and optional JSON persistence.

use std::collections::{BTreeSet, HashSet};
use std::path::{Path, PathBuf};

use serde_json::{Value, json};

/// Which right-hand inspector column hosts a card.
///
/// On screen from left to right: `[ Map ] [ Secondary (MAP & ANALYTICS) ] [ Primary (ROVER & CONTROLS) ]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum InspectorColumn {
    /// Right-most always-present inspector column (`ROVER & CONTROLS`).
    Primary,
    /// Inner collapsible inspector column (`MAP & ANALYTICS`).
    Secondary,
}

impl InspectorColumn {
    pub const fn opposite(self) -> Self {
        match self {
            Self::Primary => Self::Secondary,
            Self::Secondary => Self::Primary,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Primary => "Rover & Controls",
            Self::Secondary => "Map & Analytics",
        }
    }
}

/// Logical inspector cards that can be folded, reordered, and moved across columns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum InspectorCard {
    RoverStatus,
    LiveCamera,
    ArenaCamera,
    LiveDisplays,
    LiveAcoustic,
    FrontTerrain,
    PiLandmarks,
    Viewpoints,
    MapMetrics,
    PolarBrain,
    BeliefHistory,
    Layers,
    Calibration,
}

impl InspectorCard {
    /// Canonical list of every card in default order.
    pub const ALL: [Self; 13] = [
        Self::RoverStatus,
        Self::LiveCamera,
        Self::ArenaCamera,
        Self::LiveDisplays,
        Self::Viewpoints,
        Self::FrontTerrain,
        Self::LiveAcoustic,
        Self::MapMetrics,
        Self::PiLandmarks,
        Self::PolarBrain,
        Self::BeliefHistory,
        Self::Layers,
        Self::Calibration,
    ];

    pub const fn key(self) -> &'static str {
        match self {
            Self::RoverStatus => "rover_status",
            Self::LiveCamera => "live_camera",
            Self::ArenaCamera => "arena_camera",
            Self::LiveDisplays => "live_displays",
            Self::LiveAcoustic => "live_acoustic",
            Self::FrontTerrain => "front_terrain",
            Self::PiLandmarks => "pi_landmarks",
            Self::Viewpoints => "viewpoints",
            Self::MapMetrics => "map_metrics",
            Self::PolarBrain => "polar_brain",
            Self::BeliefHistory => "belief_history",
            Self::Layers => "layers",
            Self::Calibration => "calibration",
        }
    }

    pub fn from_key(key: &str) -> Option<Self> {
        match key {
            "rover_status" => Some(Self::RoverStatus),
            "live_camera" => Some(Self::LiveCamera),
            "arena_camera" => Some(Self::ArenaCamera),
            "live_displays" => Some(Self::LiveDisplays),
            "live_acoustic" => Some(Self::LiveAcoustic),
            "front_terrain" => Some(Self::FrontTerrain),
            "pi_landmarks" => Some(Self::PiLandmarks),
            "viewpoints" => Some(Self::Viewpoints),
            "map_metrics" => Some(Self::MapMetrics),
            "polar_brain" => Some(Self::PolarBrain),
            "belief_history" => Some(Self::BeliefHistory),
            "layers" => Some(Self::Layers),
            "calibration" => Some(Self::Calibration),
            _ => None,
        }
    }

    pub const fn title(self) -> &'static str {
        match self {
            Self::RoverStatus => "Rover status",
            Self::LiveCamera => "Live Camera",
            Self::ArenaCamera => "Arena Camera",
            Self::LiveDisplays => "Rover Displays",
            Self::LiveAcoustic => "Live Acoustic",
            Self::FrontTerrain => "Front Terrain (8x8 ToF)",
            Self::PiLandmarks => "Pi Landmarks",
            Self::Viewpoints => "Next-best viewpoints (A / B / C)",
            Self::MapMetrics => "Map metrics",
            Self::PolarBrain => "Ego-centric polar brain input",
            Self::BeliefHistory => "Belief evolution over time",
            Self::Layers => "Layers",
            Self::Calibration => "Sensor mount calibration",
        }
    }

    pub const fn default_column(self) -> InspectorColumn {
        match self {
            Self::RoverStatus
            | Self::LiveCamera
            | Self::ArenaCamera
            | Self::LiveDisplays
            | Self::Viewpoints => InspectorColumn::Primary,
            Self::FrontTerrain
            | Self::LiveAcoustic
            | Self::MapMetrics
            | Self::PiLandmarks
            | Self::PolarBrain
            | Self::BeliefHistory
            | Self::Layers
            | Self::Calibration => InspectorColumn::Secondary,
        }
    }
}

/// Complete organizable state for the two right-hand inspector columns.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InspectorLayout {
    pub secondary_column_open: bool,
    pub primary_cards: Vec<InspectorCard>,
    pub secondary_cards: Vec<InspectorCard>,
    pub collapsed_cards: BTreeSet<InspectorCard>,
    /// Clockwise desktop display rotation for the live rover camera (`0`, `90`, `180`, `270`).
    pub camera_rotation_deg: u16,
    /// Whether to show the corner live camera Picture-in-Picture inside Live `Sensors 3D`.
    pub sensor_3d_camera_pip: bool,
}

impl Default for InspectorLayout {
    fn default() -> Self {
        Self {
            secondary_column_open: true,
            primary_cards: vec![
                InspectorCard::RoverStatus,
                InspectorCard::LiveCamera,
                InspectorCard::ArenaCamera,
                InspectorCard::LiveDisplays,
                InspectorCard::Viewpoints,
            ],
            secondary_cards: vec![
                InspectorCard::FrontTerrain,
                InspectorCard::LiveAcoustic,
                InspectorCard::MapMetrics,
                InspectorCard::PiLandmarks,
                InspectorCard::PolarBrain,
                InspectorCard::BeliefHistory,
                InspectorCard::Layers,
                InspectorCard::Calibration,
            ],
            collapsed_cards: BTreeSet::new(),
            camera_rotation_deg: 0,
            sensor_3d_camera_pip: true,
        }
    }
}

impl InspectorLayout {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn cards(&self, col: InspectorColumn) -> &[InspectorCard] {
        match col {
            InspectorColumn::Primary => &self.primary_cards,
            InspectorColumn::Secondary => &self.secondary_cards,
        }
    }

    fn cards_mut(&mut self, col: InspectorColumn) -> &mut Vec<InspectorCard> {
        match col {
            InspectorColumn::Primary => &mut self.primary_cards,
            InspectorColumn::Secondary => &mut self.secondary_cards,
        }
    }

    pub fn column_of(&self, card: InspectorCard) -> Option<InspectorColumn> {
        if self.primary_cards.contains(&card) {
            Some(InspectorColumn::Primary)
        } else if self.secondary_cards.contains(&card) {
            Some(InspectorColumn::Secondary)
        } else {
            None
        }
    }

    pub fn is_collapsed(&self, card: InspectorCard) -> bool {
        self.collapsed_cards.contains(&card)
    }

    pub fn set_collapsed(&mut self, card: InspectorCard, collapsed: bool) -> bool {
        if collapsed {
            self.collapsed_cards.insert(card)
        } else {
            self.collapsed_cards.remove(&card)
        }
    }

    pub fn toggle_collapsed(&mut self, card: InspectorCard) -> bool {
        let now_collapsed = !self.is_collapsed(card);
        self.set_collapsed(card, now_collapsed);
        now_collapsed
    }

    /// True if there is at least one visible card above `card` in its column.
    pub fn can_move_up(
        &self,
        card: InspectorCard,
        is_visible: impl Fn(InspectorCard) -> bool,
    ) -> bool {
        let Some(col) = self.column_of(card) else {
            return false;
        };
        let list = self.cards(col);
        let Some(idx) = list.iter().position(|&c| c == card) else {
            return false;
        };
        list[..idx].iter().any(|&c| is_visible(c))
    }

    /// True if there is at least one visible card below `card` in its column.
    pub fn can_move_down(
        &self,
        card: InspectorCard,
        is_visible: impl Fn(InspectorCard) -> bool,
    ) -> bool {
        let Some(col) = self.column_of(card) else {
            return false;
        };
        let list = self.cards(col);
        let Some(idx) = list.iter().position(|&c| c == card) else {
            return false;
        };
        list[idx + 1..].iter().any(|&c| is_visible(c))
    }

    /// Move `card` right before the nearest preceding visible card in the same column.
    ///
    /// Skipping hidden cards guarantees that clicking "Move up" never produces an
    /// invisible no-op when mode-specific cards (such as Live Camera) are hidden.
    pub fn move_up(
        &mut self,
        card: InspectorCard,
        is_visible: impl Fn(InspectorCard) -> bool,
    ) -> bool {
        let Some(col) = self.column_of(card) else {
            return false;
        };
        let list = self.cards_mut(col);
        let Some(idx) = list.iter().position(|&c| c == card) else {
            return false;
        };
        let Some(prev_vis) = list[..idx].iter().rposition(|&c| is_visible(c)) else {
            return false;
        };
        let item = list.remove(idx);
        list.insert(prev_vis, item);
        true
    }

    /// Move `card` right after the nearest following visible card in the same column.
    pub fn move_down(
        &mut self,
        card: InspectorCard,
        is_visible: impl Fn(InspectorCard) -> bool,
    ) -> bool {
        let Some(col) = self.column_of(card) else {
            return false;
        };
        let list = self.cards_mut(col);
        let Some(idx) = list.iter().position(|&c| c == card) else {
            return false;
        };
        let Some(rel_next) = list[idx + 1..].iter().position(|&c| is_visible(c)) else {
            return false;
        };
        let target_idx = idx + 1 + rel_next;
        let item = list.remove(idx);
        list.insert(target_idx, item);
        true
    }

    /// Move `card` to the opposite inspector column.
    ///
    /// Moving a card into `Secondary` (`MAP & ANALYTICS`) automatically expands
    /// that column so the moved card remains immediately visible.
    pub fn move_to_other_column(&mut self, card: InspectorCard) -> bool {
        let Some(src) = self.column_of(card) else {
            return false;
        };
        let dst = src.opposite();
        let src_list = self.cards_mut(src);
        let Some(idx) = src_list.iter().position(|&c| c == card) else {
            return false;
        };
        let item = src_list.remove(idx);
        self.cards_mut(dst).push(item);
        if dst == InspectorColumn::Secondary {
            self.secondary_column_open = true;
        }
        true
    }

    pub fn cycle_camera_rotation_cw(&mut self) -> u16 {
        self.camera_rotation_deg = (self.camera_rotation_deg + 90) % 360;
        self.camera_rotation_deg
    }

    pub fn to_json_value(&self) -> Value {
        json!({
            "version": 1,
            "secondary_column_open": self.secondary_column_open,
            "primary_cards": self.primary_cards.iter().map(|c| c.key()).collect::<Vec<_>>(),
            "secondary_cards": self.secondary_cards.iter().map(|c| c.key()).collect::<Vec<_>>(),
            "collapsed_cards": self.collapsed_cards.iter().map(|c| c.key()).collect::<Vec<_>>(),
            "camera_rotation_deg": self.camera_rotation_deg,
            "sensor_3d_camera_pip": self.sensor_3d_camera_pip,
        })
    }

    /// Parse and sanitize a layout JSON payload.
    ///
    /// Unknown keys are ignored, duplicates are deduplicated, and any newly added
    /// [`InspectorCard`] variants missing from an older file are appended to their
    /// default column so saved layouts never lose cards across upgrades.
    pub fn from_json_value(value: &Value) -> Self {
        let secondary_column_open = value
            .get("secondary_column_open")
            .and_then(Value::as_bool)
            .unwrap_or(true);

        let mut seen = HashSet::new();
        let mut primary_cards = Vec::new();
        let mut secondary_cards = Vec::new();

        if let Some(arr) = value.get("primary_cards").and_then(Value::as_array) {
            for k in arr.iter().filter_map(Value::as_str) {
                if let Some(card) = InspectorCard::from_key(k)
                    && seen.insert(card)
                {
                    primary_cards.push(card);
                }
            }
        }
        if let Some(arr) = value.get("secondary_cards").and_then(Value::as_array) {
            for k in arr.iter().filter_map(Value::as_str) {
                if let Some(card) = InspectorCard::from_key(k)
                    && seen.insert(card)
                {
                    secondary_cards.push(card);
                }
            }
        }

        // Append any missing cards to their default column.
        for card in InspectorCard::ALL {
            if seen.insert(card) {
                match card.default_column() {
                    InspectorColumn::Primary => primary_cards.push(card),
                    InspectorColumn::Secondary => secondary_cards.push(card),
                }
            }
        }

        let mut collapsed_cards = BTreeSet::new();
        if let Some(arr) = value.get("collapsed_cards").and_then(Value::as_array) {
            for k in arr.iter().filter_map(Value::as_str) {
                if let Some(card) = InspectorCard::from_key(k) {
                    collapsed_cards.insert(card);
                }
            }
        }

        let camera_rotation_deg = match value
            .get("camera_rotation_deg")
            .and_then(Value::as_u64)
            .unwrap_or(0)
        {
            90 => 90,
            180 => 180,
            270 => 270,
            _ => 0,
        };

        let sensor_3d_camera_pip = value
            .get("sensor_3d_camera_pip")
            .and_then(Value::as_bool)
            .unwrap_or(true);

        Self {
            secondary_column_open,
            primary_cards,
            secondary_cards,
            collapsed_cards,
            camera_rotation_deg,
            sensor_3d_camera_pip,
        }
    }

    pub fn load_from_file(path: &Path) -> Option<Self> {
        let raw = std::fs::read_to_string(path).ok()?;
        let val: Value = serde_json::from_str(&raw).ok()?;
        Some(Self::from_json_value(&val))
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("create layout dir {}: {e}", parent.display()))?;
        }
        let body = serde_json::to_string_pretty(&self.to_json_value())
            .map_err(|e| format!("serialize layout json: {e}"))?;
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, format!("{body}\n"))
            .map_err(|e| format!("write temp layout {}: {e}", tmp.display()))?;
        std::fs::rename(&tmp, path)
            .map_err(|e| format!("rename layout {}: {e}", path.display()))?;
        Ok(())
    }

    /// Standard per-user configuration file path (`~/.config/mouse/desktop_layout.json`).
    pub fn default_config_path() -> Option<PathBuf> {
        if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME")
            && !xdg.is_empty()
        {
            return Some(PathBuf::from(xdg).join("mouse").join("desktop_layout.json"));
        }
        std::env::var_os("HOME").map(|home| {
            PathBuf::from(home)
                .join(".config")
                .join("mouse")
                .join("desktop_layout.json")
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn move_up_and_down_skip_hidden_cards() {
        let mut layout = InspectorLayout::default();
        // In Patrol mode, LiveCamera, ArenaCamera, and LiveDisplays are hidden between RoverStatus and Viewpoints.
        let patrol_visible = |c: InspectorCard| {
            !matches!(
                c,
                InspectorCard::LiveCamera
                    | InspectorCard::ArenaCamera
                    | InspectorCard::LiveDisplays
            )
        };

        assert!(!layout.can_move_up(InspectorCard::RoverStatus, patrol_visible));
        assert!(layout.can_move_up(InspectorCard::Viewpoints, patrol_visible));
        assert!(!layout.can_move_down(InspectorCard::Viewpoints, patrol_visible));

        assert!(layout.move_up(InspectorCard::Viewpoints, patrol_visible));
        assert_eq!(layout.primary_cards[0], InspectorCard::Viewpoints);
        assert_eq!(layout.primary_cards[1], InspectorCard::RoverStatus);

        assert!(layout.move_down(InspectorCard::Viewpoints, patrol_visible));
        assert_eq!(layout.primary_cards[0], InspectorCard::RoverStatus);
        assert_eq!(layout.primary_cards[1], InspectorCard::Viewpoints);
    }

    #[test]
    fn move_between_columns_auto_expands_collapsed_secondary() {
        let mut layout = InspectorLayout {
            secondary_column_open: false,
            ..InspectorLayout::default()
        };

        assert!(layout.move_to_other_column(InspectorCard::Viewpoints));
        assert!(layout.secondary_column_open);
        assert_eq!(
            layout.column_of(InspectorCard::Viewpoints),
            Some(InspectorColumn::Secondary)
        );
        assert_eq!(
            layout.secondary_cards.last(),
            Some(&InspectorCard::Viewpoints)
        );

        assert!(layout.move_to_other_column(InspectorCard::Layers));
        assert_eq!(
            layout.column_of(InspectorCard::Layers),
            Some(InspectorColumn::Primary)
        );
        assert_eq!(layout.primary_cards.last(), Some(&InspectorCard::Layers));
    }

    #[test]
    fn json_round_trip_and_sanitization() {
        let mut layout = InspectorLayout {
            secondary_column_open: false,
            ..InspectorLayout::default()
        };
        layout.toggle_collapsed(InspectorCard::Calibration);
        layout.toggle_collapsed(InspectorCard::BeliefHistory);
        layout.move_to_other_column(InspectorCard::Layers);
        assert_eq!(layout.cycle_camera_rotation_cw(), 90);
        layout.sensor_3d_camera_pip = false;

        let dir = std::env::temp_dir().join(format!("mouse-layout-test-{}", std::process::id()));
        let path = dir.join("desktop_layout.json");
        let _ = std::fs::remove_dir_all(&dir);
        layout.save_to_file(&path).unwrap();

        let loaded = InspectorLayout::load_from_file(&path).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(loaded, layout);

        // Partial/dirty JSON deduplicates, drops retired keys (e.g. vlm_advisor),
        // and restores missing cards to default columns.
        let dirty = json!({
            "version": 1,
            "secondary_column_open": true,
            "primary_cards": ["layers", "layers", "vlm_advisor", "not_a_card"],
            "secondary_cards": ["rover_status"],
            "collapsed_cards": ["layers", "vlm_advisor", "unknown"]
        });
        let sanitized = InspectorLayout::from_json_value(&dirty);
        assert_eq!(
            sanitized.primary_cards.len() + sanitized.secondary_cards.len(),
            InspectorCard::ALL.len()
        );
        assert_eq!(
            sanitized.column_of(InspectorCard::Layers),
            Some(InspectorColumn::Primary)
        );
        assert_eq!(
            sanitized.column_of(InspectorCard::RoverStatus),
            Some(InspectorColumn::Secondary)
        );
        assert!(sanitized.is_collapsed(InspectorCard::Layers));
        assert_eq!(sanitized.collapsed_cards.len(), 1);
    }

    #[test]
    fn reset_restores_default_layout() {
        let mut layout = InspectorLayout::default();
        assert!(layout.is_default());
        layout.toggle_collapsed(InspectorCard::MapMetrics);
        layout.move_to_other_column(InspectorCard::Layers);
        layout.secondary_column_open = false;
        assert!(!layout.is_default());
        layout.reset();
        assert!(layout.is_default());
    }
}
