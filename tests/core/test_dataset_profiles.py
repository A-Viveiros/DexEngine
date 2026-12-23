"""Anvil: catch incomplete dataset registrations before they block initial-pose repair."""

from dexengine.core.layout import DATASETS
from dexengine.core.rules.profiles import ALL, DATASET_PROFILE
from dexengine.data.readers import READERS
from dexengine.data.support.plane import OFFICIAL_ZERO, TABLETOP
from dexengine.placement.search_policy import CENTER_SCENE, DZ_CELLS


def test_active_datasets_have_profiles_and_readers() -> None:
    """Every active dataset needs a layout, a profile and a reader."""
    assert set(ALL) == DATASET_PROFILE.keys() == DATASETS.keys() == READERS.keys()


def test_dataset_policies_only_reference_active_datasets() -> None:
    """Placement and support policies must not reintroduce an inactive dataset."""
    for policy in (DZ_CELLS, CENTER_SCENE, TABLETOP, OFFICIAL_ZERO):
        assert set(policy) <= DATASET_PROFILE.keys()
