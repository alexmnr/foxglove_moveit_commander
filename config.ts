// Foxglove evaluates a single bundle. Three's Draco workers must be able to
// fetch their decoder from that bundle without a public path or an external CDN.
module.exports = {
  webpack(config) {
    config.module.rules.push({ test: /draco[\\/].*\.js$/, dependency: "url", type: "asset/inline" });
    config.output.publicPath = "";
    return config;
  },
};
