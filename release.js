const REPOSITORY = document.querySelector('meta[name="application-repository"]')?.content || "JadanPoll/Frontier.LEGO_Technic_And_Toys";
export const APP_VERSION = document.querySelector('meta[name="application-version"]')?.content || "unknown";

function pinnedCommit(pathname = location.pathname) {
  const segments = pathname.split("/").filter(Boolean);
  const [owner, name] = REPOSITORY.split("/");
  return segments.length === 4 && segments[0] === owner && segments[1] === name &&
    /^[a-f0-9]{40}$/i.test(segments[2]) && segments[3] === "index.html"
    ? segments[2]
    : null;
}

export function buildCommit() {
  return pinnedCommit() || "un-pinned";
}

export function initializeReleaseBadge(badge) {
  const [owner, name] = REPOSITORY.split("/");
  const pageUrl = (sha) => /^[a-f0-9]{40}$/i.test(sha || "")
    ? "https://rawcdn.githack.com/" + REPOSITORY + "/" + sha + "/index.html"
    : "https://raw.githack.com/" + REPOSITORY + "/refs/heads/main/index.html";
  const paint = (state) => {
    if (!state) return;
    const sha = state.sha || pinnedCommit();
    badge.href = pageUrl(sha);
    badge.textContent = state.error
      ? "v" + APP_VERSION + (sha ? " · offline · " + sha.slice(0, 7) : " · update check unavailable")
      : "v" + APP_VERSION + " · " + sha.slice(0, 7);
    badge.title = state.error
      ? "LEGO Workbench v" + APP_VERSION + " · latest check unavailable; " + (sha ? "using known build " + sha : "open the mutable main build")
      : "LEGO Workbench v" + APP_VERSION + " · latest main " + sha + " · open current build";
    badge.setAttribute("aria-label", badge.title);
    badge.dataset.state = state.error ? "offline" : "current";
  };

  badge.href = pageUrl(pinnedCommit());
  badge.textContent = "v" + APP_VERSION + " · checking";
  badge.title = "LEGO Workbench v" + APP_VERSION + " · checking the latest main commit";
  badge.setAttribute("aria-label", badge.title);
  paint(window.__LEGO_RELEASE_STATE__);
  window.__LEGO_RELEASE_CHECK__?.then(paint);
}
