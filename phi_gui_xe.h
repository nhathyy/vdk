#pragma once

constexpr unsigned long tinhPhiGuiXe(unsigned long soGiayGui) {
  constexpr unsigned long giayMienPhi = 5;
  constexpr unsigned long giayMoiBlock = 10;
  constexpr unsigned long giaMoiBlock = 5000;
  if (soGiayGui <= giayMienPhi) return 0;
  const unsigned long giayTinhPhi = soGiayGui - giayMienPhi;
  return (1 + (giayTinhPhi - 1) / giayMoiBlock) * giaMoiBlock;
}
