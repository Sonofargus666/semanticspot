"""Baseline language-to-goal grounding. No ROS dependency; no LLM yet.

This is a deterministic baseline, NOT a trained AI model.
It resolves language against a manually labeled factory map.
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Resolution:
    status: str  # resolved | ambiguous | not_found
    message: str
    candidate_ids: tuple[str, ...] = ()
    goal: dict[str, Any] | None = None


def normalize(value: str) -> str:
    return re.sub(r"\s+", " ", re.sub(r"[^a-z0-9 ]+", " ", value.lower())).strip()


def phrase_in(text: str, phrase: str) -> bool:
    """Require full word boundaries to avoid matching 'inspection' in other words."""
    return bool(re.search(r"(?<!\w)" + re.escape(normalize(phrase)) + r"(?!\w)", normalize(text)))


class GoalResolver:
    def __init__(self, map_path: str | Path) -> None:
        self.map_data = json.loads(Path(map_path).read_text(encoding="utf-8"))
        self.stations: list[dict[str, Any]] = self.map_data["stations"]
        self.by_id = {station["id"]: station for station in self.stations}
        self.pending_ids: tuple[str, ...] = ()

    @staticmethod
    def _describe(station: dict[str, Any]) -> str:
        near = ", ".join(station["near"])
        return f"{station['name']} ({station['area']}; near {near})"

    def _resolved(self, station: dict[str, Any]) -> Resolution:
        self.pending_ids = ()
        pose = station["pose"]
        goal = {"station_id": station["id"], "frame_id": self.map_data["frame_id"],
                "x": pose["x"], "y": pose["y"], "yaw_deg": pose["yaw_deg"]}
        return Resolution("resolved", f"Goal selected: {self._describe(station)}", (station["id"],), goal)

    def _ambiguity(self, stations: list[dict[str, Any]]) -> Resolution:
        self.pending_ids = tuple(s["id"] for s in stations)
        choices = "\n".join(f"  {i}. {self._describe(s)}" for i, s in enumerate(stations, 1))
        return Resolution("ambiguous", "I found multiple matching stations. Which one do you mean?\n"
                          + choices + "\nChoose a number or specify a landmark (e.g. 'near the red machine').",
                          self.pending_ids)

    def resolve(self, instruction: str) -> Resolution:
        text = normalize(instruction)
        if not text:
            return Resolution("not_found", "Please enter a navigation instruction.")

        # Follow-up clarification: index (1, 2) or reference to an area/landmark.
        if self.pending_ids:
            candidates = [self.by_id[item] for item in self.pending_ids]
            if text.isdigit():
                index = int(text) - 1
                if 0 <= index < len(candidates):
                    return self._resolved(candidates[index])
                return Resolution("ambiguous", "That number is not an available option.", self.pending_ids)
            matches = [s for s in candidates if phrase_in(text, s["area"]) or
                       any(phrase_in(text, landmark) for landmark in s["near"]) or
                       phrase_in(text, s["name"]) or phrase_in(text, s["id"].replace("_", " "))]
            if len(matches) == 1:
                return self._resolved(matches[0])
            if len(matches) > 1:
                return self._ambiguity(matches)
            # A new explicit navigation request replaces the previous clarification.
            if not any(phrase_in(text, station["type"]) for station in self.stations):
                return Resolution("ambiguous", "I could not disambiguate that. Choose a number or landmark.", self.pending_ids)
            self.pending_ids = ()

        types = sorted({s["type"] for s in self.stations}, key=len, reverse=True)
        requested_type = next((type_name for type_name in types if phrase_in(text, type_name)), None)
        if requested_type is None:
            return Resolution("not_found", "Unknown destination. Try: " + ", ".join(types))

        candidates = [station for station in self.stations if station["type"] == requested_type]
        # Qualifying landmark and area are grounded only to labeled map facts.
        landmark_terms = sorted({landmark for s in self.stations for landmark in s["near"]}, key=len, reverse=True)
        mentioned_landmarks = [landmark for landmark in landmark_terms if phrase_in(text, landmark)]
        if mentioned_landmarks:
            candidates = [s for s in candidates if all(term in s["near"] for term in mentioned_landmarks)]
        areas = {s["area"] for s in self.stations}
        mentioned_areas = [area for area in areas if re.search(r"\b(?:in|at|on) (?:the )?" + re.escape(area) + r"\b", text)]
        if mentioned_areas:
            candidates = [s for s in candidates if s["area"] in mentioned_areas]
        if not candidates:
            self.pending_ids = ()
            return Resolution("not_found", "No matching station in the semantic map. I will not send a goal.")
        if len(candidates) == 1:
            return self._resolved(candidates[0])
        return self._ambiguity(candidates)
