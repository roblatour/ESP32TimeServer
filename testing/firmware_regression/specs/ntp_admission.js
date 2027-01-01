const debugVariants = [{ debugEnabled: false }, { debugEnabled: true }];

module.exports = [
  { name: "ingress", sources: ["ingress_test.cpp"], modules: ["ntp/ntp_engine.cpp"], variants: debugVariants, debugCrt: true },
  { name: "load", sources: ["load_test.cpp"], modules: ["ntp/ntp_engine.cpp"], variants: debugVariants },
];