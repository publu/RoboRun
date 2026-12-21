"""Playwright checks for an empty dashboard connected to a real arm and local VLM."""

from playwright.sync_api import expect


def check_unconfigured(page):
    expect(page.locator("#consent")).to_be_disabled()
    expect(page.locator("#sharing")).to_have_text(
        "Configure a model first to preview what will be shared."
    )


def check_scene(page):
    with page.expect_response(
        lambda r: r.url.endswith("/agent/ask") and r.request.method == "POST",
        timeout=90000,
    ) as reply:
        page.locator("#scene").click()
    result = reply.value.json()
    assert result["mode"] == "describe" and result["proposal"] is None
    assert "proposal_id" not in result
    assert result["state"] == "answered" and result["answer"].strip()
    expect(page.locator("#answer")).to_contain_text("Unverified model text")
    expect(page.locator("#answer")).to_contain_text("Read-only scene check")
    expect(page.locator("#approve")).to_be_hidden()
    if result.get("proposal_suppressed"):
        expect(page.locator("#answer")).to_contain_text("Unsolicited action ignored")


def check_units(page, field, unit):
    label = page.locator("#args label").first
    expect(label.locator("input")).to_have_attribute("title", "Schema field · " + field)
    text = label.inner_text().lower()
    assert text.endswith(" " + unit) and text.count(unit) == 1, text
