"""Unit tests for Item 2: heading label / arrow synchronization and dashed unknown border edges."""
from playwright.sync_api import expect
import pytest
from test_web_cockpit_e2e import live_stack  # noqa: F401
from test_web_modes_e2e import web  # noqa: F401

def test_heading_label_synchronization_with_heading_index(web):
    page = web.page
    # Verify that when pose update has heading=3 (West), the chip displays W
    page.evaluate("""() => {
        window.dispatchEvent(new CustomEvent('mock-telemetry', {
            detail: {
                pose: { row: 2, col: 0, heading: 3, inside_maze: true }
            }
        }));
    }""")
    expect(page.get_by_test_id("maze-robot-cell")).to_contain_text("(2,0) W")

    # When heading is 0 (North), chip displays N
    page.evaluate("""() => {
        window.dispatchEvent(new CustomEvent('mock-telemetry', {
            detail: {
                pose: { row: 2, col: 0, heading: 0, inside_maze: true }
            }
        }));
    }""")
    expect(page.get_by_test_id("maze-robot-cell")).to_contain_text("(2,0) N")

def test_map_legend_has_unknown_border_item(web):
    page = web.page
    legend = page.get_by_test_id("map-legend")
    expect(legend).to_contain_text("Unknown Border (dashed)")
