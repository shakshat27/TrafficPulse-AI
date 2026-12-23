import json
import threading
import urllib.error
import urllib.request

import pytest

from trafficpulse.city import CONTROLLERS, City, run
from trafficpulse.cityweb import Show, serve


@pytest.mark.parametrize("controller", sorted(CONTROLLERS))
def test_boards_hold_against_every_controller_and_no_car_is_lost(controller):
    c = City(demand=1.2, seed=3)
    ctl = CONTROLLERS[controller]()
    last, yellow_or_red = [c.lamps(j) for j in range(25)], [1] * 25  # red at t = 0 too
    for _ in range(900):
        c.step(ctl.decide(c.view()))
        for j in range(25):
            now = c.lamps(j)
            assert now.count("R") >= 1
            assert not ("G" in last[j] and "G" in now and now != last[j])  # never green to green
            if "G" in now:
                assert "G" in last[j] or yellow_or_red[j] >= (3 if c.t < 10 else 5)  # yellow + all red
                yellow_or_red[j] = 0
            else:
                yellow_or_red[j] += 1
            last[j] = now
        assert c.entered == c.finished + c.waiting + len(c.roads)
    assert c.conflicts == 0 and c.finished > 500


def test_without_boards_a_hostile_controller_causes_conflicts():
    assert run("hostile", 5, guarded=False).conflicts > 1000


def test_pressure_beats_fixed_time_on_the_same_cars():
    a, b = (run(n, 30, demand=1.2, seed=5) for n in ("pressure", "fixed"))
    assert a.mean_delay < b.mean_delay


def test_both_cities_get_the_same_cars():
    s = Show("hostile")
    for _ in range(300):
        s.step()
    assert s.cities["with"].entered == s.cities["without"].entered


def test_web_view():
    srv = serve(0, Show(speed=0))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{srv.server_address[1]}"

    def post(data, **headers):
        return urllib.request.urlopen(urllib.request.Request(url + "/set", data=data, headers=headers)).status

    try:
        assert b"TrafficPulse city" in urllib.request.urlopen(url).read()
        assert post(b'{"controller":"hostile","demand":2}') == 200
        s = json.load(urllib.request.urlopen(url + "/state"))
        assert s["controller"] == "hostile" and s["demand"] == 2 and len(s["cities"]["with"]["lamps"]) == 25
        for body, headers in ((b"nope", {}), (b"{}", {"Origin": "http://evil.example"})):
            with pytest.raises(urllib.error.HTTPError):
                post(body, **headers)
    finally:
        srv.shutdown()
        srv.server_close()
