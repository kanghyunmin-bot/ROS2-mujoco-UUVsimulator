"""Missing delivery metadata and drops must stay visible in the benchmark."""
import pytest

from tools.station_observations import Delivery


def test_discontinuous_sequence_and_missing_delivery_stamp():
    audit = Delivery()
    for i in (10, 11, 13, 13):
        audit.record("imu", dict(seq=i, capture_s=float(i), arrival_s=i+.002))
    audit.record("ping360", dict(seq=1, capture_s=1., profile=[1]))
    audit.record("vehicle", {})
    data = audit.report()
    assert data["imu"]["packets"] == 4
    assert data["imu"]["discontinuities"] == 2
    assert data["imu"]["modeled_median_ms"] == pytest.approx(2.)
    assert data["ping360"]["modeled_median_ms"] is None
    assert data["bar30"]["packets"] == 0


@pytest.mark.parametrize("arrival", [.9, float("nan")])
def test_invalid_delay_rejected(arrival):
    with pytest.raises(ValueError):
        Delivery().record("bar30", dict(seq=7, capture_s=1., arrival_s=arrival))


def test_tree_cpu_treats_reused_pids_as_new_processes():
    from tools.station_resources import cpu_percent
    assert cpu_percent({(101, 3): 1., (102, 4): 400.},
                       {(101, 3): 2.5, (102, 5): 0.}, 1.) == 150.
