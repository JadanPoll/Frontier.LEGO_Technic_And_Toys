const OWNER = "JadanPoll";
const REPOSITORY = "Frontier.LEGO_Technic_And_Toys";
export const APP_VERSION = "0.8.1";

function pinnedCommit(pathname) {
  return pathname.match(new RegExp("/" + OWNER + "/" + REPOSITORY + "/([a-f0-9]{40})/index\\.html$", "i"))?.[1] || null;
}

export function buildCommit(pathname = location.pathname) {
  return pinnedCommit(pathname) || "un-pinned";
}

export function initializeReleaseBadge(badge) {
  const latestUrl = (sha) => "https://raw.githack.com/" + OWNER + "/" + REPOSITORY + "/" + sha + "/index.html";
  const current = pinnedCommit(location.pathname);
  const hostedPreview = location.hostname === "raw.githack.com";

  badge.href = current ? latestUrl(current) : latestUrl("main");
  badge.textContent = "v" + APP_VERSION + " · checking";
  badge.title = "LEGO Workbench v" + APP_VERSION + " · checking the latest main commit";
  badge.setAttribute("aria-label", badge.title);

  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 8000);
  fetch("https://api.github.com/repos/" + OWNER + "/" + REPOSITORY + "/commits/main", {
    cache: "no-store",
    signal: controller.signal,
    headers: { Accept: "application/vnd.github+json" },
  }).then((response) => {
    if (!response.ok) throw new Error("GitHub API " + response.status);
    return response.json();
  }).then(({ sha }) => {
    if (!/^[a-f0-9]{40}$/i.test(sha || "")) throw new Error("GitHub returned an invalid commit");
    badge.href = latestUrl(sha);
    badge.textContent = "v" + APP_VERSION + " · " + sha.slice(0, 7);
    badge.title = "LEGO Workbench v" + APP_VERSION + " · latest main " + sha + " · open current build";
    badge.setAttribute("aria-label", badge.title);
    badge.dataset.state = "current";
    if (hostedPreview && current !== sha) {
      badge.textContent = "v" + APP_VERSION + " · updating";
      location.replace(latestUrl(sha));
    }
  }).catch((error) => {
    badge.textContent = "v" + APP_VERSION + " · offline";
    badge.title = "LEGO Workbench v" + APP_VERSION + " · latest commit check unavailable (" + error.message + ")";
    badge.setAttribute("aria-label", badge.title);
    badge.dataset.state = "offline";
  }).finally(() => clearTimeout(timeout));
}
