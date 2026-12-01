"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car.fw_query_definitions import AddrType, LiveFwVersions, OfflineFwVersions


def get_matched_ecus(live_fw_versions: LiveFwVersions, fws: OfflineFwVersions) -> set[AddrType]:
  """Addresses of database ECUs for which a live FW version was found and is listed for this candidate."""
  matched = set()
  for ecu, expected_versions in fws.items():
    addr = ecu[1:]
    if any(fw in expected_versions for fw in live_fw_versions.get(addr, set())):
      matched.add(addr)
  return matched


def resolve_exact_fw_matches(matches: set[str], live_fw_versions: LiveFwVersions,
                             candidates_fw: dict[str, OfflineFwVersions]) -> set[str]:
  """
    Tie-break for exact FW matching when several platforms of one brand match.

    A candidate is dropped if the set of ECUs it matched is a strict subset of the set matched by another candidate,
    i.e. the other platform is strictly more specific for the FW that was actually seen.

    Example: KIA_SPORTAGE_5TH_GEN_NON_SCC only lists the front camera, which it shares with KIA_SPORTAGE_5TH_GEN.
    An SCC Sportage matches both, but also matches its SCC radar (0x7d0), so it resolves to KIA_SPORTAGE_5TH_GEN.
    A non-SCC Sportage has no radar and fails KIA_SPORTAGE_5TH_GEN (fwdRadar is essential), so it matches only the
    non-SCC platform.

    This only applies when exact matching is already ambiguous, which previously produced no FW fingerprint at all.
  """
  if len(matches) < 2:
    return matches

  matched_ecus = {c: get_matched_ecus(live_fw_versions, candidates_fw[c]) for c in matches}
  return {c for c in matches if not any(matched_ecus[c] < matched_ecus[o] for o in matches if o != c)}
