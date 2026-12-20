"""Smoke-test a built replay site in Chromium."""

import argparse
import json
import math
from itertools import groupby
from pathlib import Path

from playwright.sync_api import expect, sync_playwright


def download_replay(page):
    with page.expect_download() as download:
        page.locator("#download").click()
    return json.loads(Path(download.value.path()).read_text(encoding="utf-8"))


def verify_main(url: str, executable: str | None, commit: str) -> None:
    """Run both questions against a live release without intercepting requests."""
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(executable_path=executable)
        page = browser.new_page()
        page.goto(url, wait_until="domcontentloaded")
        page.locator('a[href="play.html?branch=main"]').click()
        expect(page.locator("#build-version")).to_have_text(f"main · {commit[:8]}", timeout=30000)
        release = page.evaluate("() => window.replayOnline.loadRelease()")
        assert release["commit"] == release["simulator"] == commit
        for name in ("flatbread_search.py", "flatbread_simulator.py",
                     "flatbread_official.py", "flatbread_game.py"):
            assert release["modules"][name] == Path(__file__).with_name(name).read_text(encoding="utf-8"), name
        for question in (3, 4):
            seed = 85523200 + question
            game = page.evaluate("""async params => await window.replayOnline.request(
                "/api/games", params)""", dict(question=question, seed=seed))
            assert game["algorithm_commit"] == game["simulator_commit"] == commit
            assert game["algorithm_branch"] == "main"
            assert game["scenario"]["seed"] == seed and game["scenario"]["question"] == question
            r = game["result"]
            assert r["complete"] and r["eaten"] == r["total"] > 0
            duration = math.fsum(a["duration_s"] for a in r["actions"])
            assert abs(duration - r["time_until_strategy_stops_s"]) < 1e-6
            assert abs(duration/r["total"] - r["seconds_per_flatbread"]) < 1e-6
            print(f"main {commit} Q{question} seed {seed}: {r['eaten']}/{r['total']}, "
                  f"{len(r['actions'])} actions, stop {duration:.3f}s", flush=True)
        browser.close()


def check(url: str, executable: str | None) -> None:
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(executable_path=executable)
        page = browser.new_page(accept_downloads=True)
        page.goto(url, wait_until="domcontentloaded")
        local = page.request.get(url.rstrip("/") + "/release.json").json()
        branch = local["branch"]
        assert "flatbread_official.py" in local["modules"]
        page.locator('a[href="official.html"]').click()
        expect(page.locator("#start")).to_be_enabled()
        expect(page.locator("#branch option")).to_have_text(["main", "W"])
        page.select_option("#branch", "W")
        expect(page.locator("#branch")).to_have_value("W")
        page.locator('a[href="./"]').click()
        links = page.locator("nav a")
        expect(links).to_have_count(2)
        page.locator(f'a[href="play.html?branch={branch}"]').click()
        expect(page.locator("#build-version")).to_have_text(f"{branch} · {local['commit'][:8]}")
        expect(page.locator("#quit")).to_be_hidden()

        directional_seed = 49657297535207
        page.locator("#seed").fill(str(directional_seed))
        page.locator("#new-game").click()
        expect(page.locator("#download")).to_be_visible(timeout=300_000)
        page.locator("#finish").click()
        game = download_replay(page)
        assert game["algorithm_branch"] == branch and game["algorithm_commit"] == local["commit"]
        assert game["scenario"]["question"] == 4 and game["scenario"]["seed"] == directional_seed
        assert game["result"]["threshold_seconds"] == 250
        assert game["result"]["threshold_inclusive"] is False
        result = game["result"]
        assert abs(result["seconds_per_flatbread"]
                   - result["time_until_strategy_stops_s"] / result["total"]) < 1e-9
        assert result["seconds_per_flatbread"] >= result["seconds_per_flatbread_to_last_bite"]
        assert game["result"]["eaten"] == game["result"]["total"] == 15
        # This fixture takes 5291.25 simulated seconds with the strip sweep.
        # Guard the whole route, not the order in which one strip is searched.
        assert result["time_until_strategy_stops_s"] <= 5300
        assert abs(sum(a["duration_s"] for a in result["actions"])
                   - result["time_until_strategy_stops_s"]) < 1e-6
        positions = {bread["channel"]: bread["position"] for bread in game["scenario"]["flatbreads"]}
        identified = set()
        eaten = set()
        for action in result["actions"]:
            if action["action"] == "identify" and action["result"] is not None:
                ch = action["channel"]
                assert action["result"] == positions[ch]
                assert math.dist(action["position_m"], positions[ch]) <= 20
                identified.add(ch)
            elif action["action"] == "eat":
                ch = action["channel"]
                assert action["result"] is True and ch in identified and ch not in eaten
                assert action["position_m"] == positions[ch]
                eaten.add(ch)
        assert identified == eaten == set(positions)

        page.locator("#action-log summary").click()
        page.locator("#robot-view").click()
        page.locator("#restart").click()
        expect(page.locator("#log-count")).to_have_text("0")
        expect(page.locator("#log-rows li:visible")).to_have_count(0)
        expect(page.locator("#show-route")).to_be_disabled()
        expect(page.locator("#verdict")).to_be_hidden()
        first = next(action for action in game["result"]["actions"]
                     if action["action"] == "listen" and action["result"] == "bearing")
        page.locator("#seek").evaluate("(input, time) => { input.value = time; input.dispatchEvent(new Event('input')); }",
                                      first["elapsed_s"] + .02)
        expect(page.locator("#log-rows li:visible").last).to_contain_text(f"#{first['channel']}")
        page.locator("#robot-view").click()
        page.locator("#action-log summary").click()

        # Simulate a newer atomic release on this tab. Its ten games must use
        # a single source bundle, even if the live release changes again.
        updated_commit = "a" * 40 if game["algorithm_commit"] != "a" * 40 else "b" * 40
        release_requests = []

        def update_release(route):
            response = route.fetch()
            data = response.json()
            data["commit"] = updated_commit
            release_requests.append(data["commit"])
            route.fulfill(response=response, json=data)

        page.route("**/release.json", update_release)
        page.locator("#create-game").get_by_text("第三问 · 全向", exact=True).click()
        series_seed = 61110
        page.locator("#seed").fill(str(series_seed))
        page.locator("#new-series").click()
        expect(page.locator("#series")).to_be_visible(timeout=300_000)
        expect(page.locator("#new-series")).to_be_enabled()
        rows = page.locator("#series-games button")
        expect(rows).to_have_count(10)
        assert release_requests == [updated_commit]
        cases = [line.split(" · ") for line in rows.all_inner_texts()]
        assert [int(case[0]) for case in cases] == list(range(series_seed, series_seed + 10))
        assert all(len(set(case[1].split("/"))) == 1 for case in cases)
        passes = [case[-1] == "达标" for case in cases]
        longest = max((sum(1 for _ in run) for ok, run in groupby(passes) if ok), default=0)
        expect(page.locator("#series-summary")).to_have_text(
            f"{sum(passes)}/10 局达标 · 最长 {longest} 连 · 10/10 局全吃完"
        )
        expect(page.locator("#series-average")).to_contain_text("非 16 枚 · 7 局退出均值")
        rows.nth(6).click()
        replay = download_replay(page)
        assert replay["scenario"]["seed"] == series_seed + 6 and replay["result"]["threshold_seconds"] == 150
        assert replay["algorithm_commit"] == updated_commit

        page.reload(wait_until="domcontentloaded")
        expect(page.locator("#history-count")).to_have_text("11 局")
        expect(page.locator("#history button")).to_have_count(11)

        # 地图编辑器：手动放置、按题号分开保存、用自定地图开局
        page.locator("#editor-toggle").click()
        expect(page.locator("#edit-badge")).to_be_visible()
        expect(page.locator("#editor-count")).to_have_text("0/16 枚")

        def set_coord(selector, value):
            locator = page.locator(selector)
            locator.fill(str(value))
            locator.press("Tab")

        def place_at_edge(fx, fy, x, y):
            page.locator("#map").scroll_into_view_if_needed()
            box = page.locator("#map").bounding_box()
            page.mouse.click(box["x"] + box["width"] * fx, box["y"] + box["height"] * fy)
            if abs(x) >= abs(y):
                set_coord("#edit-y", y)
                set_coord("#edit-x", x)
            else:
                set_coord("#edit-x", x)
                set_coord("#edit-y", y)

        place_at_edge(0.55, 0.50, 1800, 0)
        expect(page.locator("#editor-count")).to_have_text("1/16 枚")
        place_at_edge(0.45, 0.60, 0, 1800)
        expect(page.locator("#editor-count")).to_have_text("2/16 枚")
        place_at_edge(0.60, 0.62, -1272.7921038313202, 1272.7921038313202)
        expect(page.locator("#editor-count")).to_have_text("3/16 枚")
        page.locator('input[name="edit-question"][value="4"]').check(force=True)
        expect(page.locator("#editor-count")).to_have_text("0/16 枚")
        page.locator('input[name="edit-question"][value="3"]').check(force=True)
        expect(page.locator("#editor-count")).to_have_text("3/16 枚")
        page.locator("#editor-run").click()
        expect(page.locator("#loading")).to_be_hidden(timeout=120_000)
        expect(page.locator("#map-detail")).to_contain_text("自定地图")
        expect(page.locator("#finish")).to_be_enabled()
        page.locator("#finish").click()
        custom = download_replay(page)
        assert custom["custom"] is True
        assert custom["scenario"]["question"] == 3 and custom["scenario"]["seed"] == 0
        assert custom["result"]["total"] == 3 and custom["result"]["complete"] is True
        edge_distances = [math.hypot(*bread["position"]) for bread in custom["scenario"]["flatbreads"]]
        assert all(distance <= 1800.0 + 1e-6 for distance in edge_distances)
        assert sum(distance >= 1799.999 for distance in edge_distances) == 3
        expect(page.locator("#history-count")).to_have_text("12 局")

        # Test the remote branch even when running CI without GitHub API access.
        other = "main" if branch == "W" else "W"
        repo = "Susuny001/Unknown_Project"
        page.unroute("**/release.json")
        ref = {"ref": f"refs/heads/{other}", "object": {"sha": updated_commit}}
        cors = {"Access-Control-Allow-Origin": "*"}
        page.route(f"https://api.github.com/repos/{repo}/git/ref/heads/{other}",
                   lambda route: route.fulfill(headers=cors, json=ref))
        source = local["modules"]["flatbread_search.py"] + "\n# alternate source\n"
        page.route(f"https://raw.githubusercontent.com/{repo}/{updated_commit}/solution/flatbread_search.py",
                   lambda route: route.fulfill(body=source, headers=cors))
        page.locator("#switch-branch").click()
        page.locator(f'a[href="play.html?branch={other}"]').click()
        expect(page.locator("#build-version")).to_have_text(f"{other} · {updated_commit[:8]}")
        expect(page.locator("#history-count")).to_have_text("0 局")
        bundle = page.evaluate("() => window.replayOnline.loadRelease()")
        assert bundle["modules"]["flatbread_search.py"] == source
        assert bundle["modules"]["flatbread_simulator.py"] == local["modules"]["flatbread_simulator.py"]
        if "policies" in local:
            # Exercise a packaged W game without GitHub, a CDN or browser
            # storage. A failure to save must not prevent playback/download.
            isolated = browser.new_page(accept_downloads=True)
            isolated.route("https://api.github.com/**", lambda route: route.abort())
            isolated.route("https://raw.githubusercontent.com/**", lambda route: route.abort())
            isolated.route("https://*.jsdelivr.net/**", lambda route: route.abort())
            isolated.add_init_script("""
                Object.defineProperty(AbortSignal, "timeout", {value: undefined});
                Object.defineProperty(window, "indexedDB", {
                    get() { throw new DOMException("Storage disabled", "SecurityError"); }
                });
            """)
            expected = local["commit"] if branch == "W" else local["policies"]["W"]["commit"]
            isolated.goto(url.rstrip("/") + "/play.html?branch=W", wait_until="domcontentloaded")
            isolated.locator("#seed").fill("72017")
            isolated.locator("#new-game").click()
            expect(isolated.locator("#download")).to_be_visible(timeout=120_000)
            isolated.locator("#finish").click()
            packaged = download_replay(isolated)
            assert packaged["algorithm_commit"] == expected
            assert packaged["algorithm_branch"] == "W" and packaged["result"]["complete"]
            assert packaged["simulator_commit"] == local["commit"]
            expect(isolated.locator("#history-count")).to_have_text("1 局")
            isolated.locator("#history button").click()
            expect(isolated.locator("#message")).to_be_empty()
            isolated.close()
        browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("url")
    parser.add_argument("--chromium", help="Use this installed Chromium instead of Playwright's.")
    parser.add_argument("--verify-main", metavar="SHA", help="verify a deployed main release and run Q3/Q4")
    args = parser.parse_args()
    if args.verify_main:
        verify_main(args.url, args.chromium, args.verify_main)
    else:
        check(args.url, args.chromium)
