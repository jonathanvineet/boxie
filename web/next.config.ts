import type { NextConfig } from "next";

const nextConfig: NextConfig = {
  // parts.json (3.5 MB of CAD meshes) is served from /public, cached for an hour
  async headers() {
    return [{ source: "/parts.json", headers: [{ key: "Cache-Control", value: "public, max-age=3600, stale-while-revalidate=86400" }] }];
  },
};

export default nextConfig;
