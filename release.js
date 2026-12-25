const OWNER = "JadanPoll";
const REPOSITORY = "Frontier.LEGO_Technic_And_Toys";
export const APP_VERSION = document.querySelector('meta[name="application-version"]')?.content || "unknown";

function pinnedCommit(pathname) {
  return pathname.match(new RegExp("/" + OWNER + "/" + REPOSITORY + "/([a-f0-9]{40})/index\\.html$", "i"))?.[1] || null;
}

export function buildCommit(pathname = location.pathname) {
  return pinnedCommit(pathname) || "un-pinned";
}

export function initializeReleaseBadge(badge) {
  const latestUrl = (sha) => "https://raw.githack.com/" + OWNER + "/" + REPOSITORY + "/" + sha + "/index.html";
  const current = pinnedCommit(location.pathname);
  badge.href = current ? latestUrl(current) : latestUrl("main");
  badge.textContent = "v" + APP_VERSION + " · checking";
  badge.title = "LEGO Workbench v" + APP_VERSION + " · checking the latest main commit";
  badge.setAttribute("aria-label", badge.title);

  const check = window.__LEGO_RELEASE_CHECK__;
  if (!check) {
    badge.textContent = "v" + APP_VERSION + " · check unavailable";
    badge.dataset.state = "offline";
    return;
  }
  check.then(({ sha, error }) => {
    if (error) throw error;
    badge.href = latestUrl(sha);
    badge.textContent = "v" + APP_VERSION + " · " + sha.slice(0, 7);
    badge.title = "LEGO Workbench v" + APP_VERSION + " · latest main " + sha + " · open current build";
    badge.setAttribute("aria-label", badge.title);
    badge.dataset.state = "current";
  }).catch((error) => {
    badge.textContent = "v" + APP_VERSION + " · offline";
    badge.title = "LEGO Workbench v" + APP_VERSION + " · latest commit check unavailable (" + error.message + ")";
    badge.setAttribute("aria-label", badge.title);
    badge.dataset.state = "offline";
  });
}
