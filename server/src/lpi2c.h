/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 * Author(s): Christian Pötzsch <christian.poetzsch@kernkonzept.com>
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/drivers/hw_mmio_register_block>
#include <l4/re/util/object_registry>
#include <l4/util/util.h>
#include <l4/sys/irq>
#include <l4/sys/ipc.h>
#include <l4/sys/kip.h>

#include "debug.h"
#include "controller.h"
#include "util.h"

namespace Lpi2c
{

static Dbg warn() { return Dbg(Dbg::Warn, "LPI2C"); }
static Dbg info() { return Dbg(Dbg::Info, "LPI2C"); }
static Dbg trace() { return Dbg(Dbg::Trace, "LPI2C"); }

/// Register offsets and bits of the LPI2C controller (master part).
enum Regs : unsigned
{
  Param  = 0x04,
  Mcr    = 0x10,
  Msr    = 0x14,
  Mier   = 0x18,
  Mcfgr1 = 0x24,
  Mcfgr2 = 0x28,
  Mccr0  = 0x48,
  Mfcr   = 0x58,
  Mfsr   = 0x5c,
  Mtdr   = 0x60,
  Mrdr   = 0x70,
};

enum Mcr_bits : l4_uint32_t
{
  Mcr_men = 1u << 0,
  Mcr_rst = 1u << 1,
  Mcr_rtf = 1u << 8,
  Mcr_rrf = 1u << 9,
};

enum Msr_bits : l4_uint32_t
{
  Msr_tdf  = 1u << 0,
  Msr_rdf  = 1u << 1,
  Msr_epf  = 1u << 8,
  Msr_sdf  = 1u << 9,
  Msr_ndf  = 1u << 10,
  Msr_alf  = 1u << 11,
  Msr_fef  = 1u << 12,
  Msr_pltf = 1u << 13,
  Msr_mbf  = 1u << 24,
  Msr_bbf  = 1u << 25,

  Msr_errors = Msr_ndf | Msr_alf | Msr_fef | Msr_pltf,
  Msr_flags  = Msr_epf | Msr_sdf | Msr_errors,
};

/// Interrupt enable bits, they match the flags of the status register.
enum Mier_bits : l4_uint32_t
{
  Mier_tdie  = 1u << 0,
  Mier_rdie  = 1u << 1,
  Mier_sdie  = 1u << 9,
  Mier_errors = Msr_errors, ///< NAK, arbitration lost, FIFO error, timeout
};

/// Commands in bits 10:8 of the transmit data register.
enum Cmd : l4_uint32_t
{
  Cmd_tx_data  = 0u << 8,
  Cmd_rx_data  = 1u << 8, ///< receive DATA + 1 bytes
  Cmd_stop     = 2u << 8,
  Cmd_start    = 4u << 8, ///< (repeated) start and transmit address
};

enum { Mrdr_rxempty = 1u << 14 };

/// Address byte of the general call: address 0, write.
enum { General_call = 0x00 };

enum Mcfgr2_bits : l4_uint32_t
{
  Mcfgr2_busidle_max = 0xfff,
  Mcfgr2_filtscl_shift = 16,
  Mcfgr2_filtsda_shift = 24,
};

/**
 * i.MX LPI2C controller in master mode, as found on the i.MX93 and i.MX95.
 *
 * The SCL frequency is 100 kHz. The SCL dividers are derived from the rate of
 * the input clock of the controller, which the vbus device provides as clock
 * resource (24 MHz without one).
 *
 * A transfer waits for the interrupt of the controller for FIFO space,
 * received data, the STOP and the error flags. Without an interrupt resource
 * the driver polls.
 */
class Ctrl_lpi2c : public Ctrl_base
{
public:
  Ctrl_lpi2c() = default;

  bool probe(L4::Cap<L4vbus::Vbus> vbus, L4::Cap<L4::Icu> icu) override;
  char const *name() override { return _compatible[0]; }

  void setup(L4Re::Util::Object_registry *registry) override;
  long read(l4_uint16_t addr, l4_uint8_t *buf, unsigned len) override
  { return transfer(addr, nullptr, 0, buf, len); }

  long write(l4_uint16_t addr, l4_uint8_t const *buf, unsigned len) override
  { return transfer(addr, buf, len, nullptr, 0); }

  long write_read(l4_uint16_t addr, l4_uint8_t *write_buf, unsigned write_len,
                  l4_uint8_t *read_buf, l4_uint8_t read_len) override
  { return transfer(addr, write_buf, write_len, read_buf, read_len); }

private:
  enum
  {
    Bus_speed_hz = 100000,
    Default_clock_hz = 24000000,
    Poll_interval_us = 20,
    Poll_timeout_us = 10000,  ///< longest wait for one event
    Busy_timeout_us = 1000,   ///< longest wait for an idle bus
    Max_rx_chunk = 256,
    Glitch_filter_cycles = 2,
    Bus_idle_us = 100,
  };

  /*
   * An interrupt that arrives after a wait timed out is received by the
   * server loop. It is ignored, the next wait checks the status anyway.
   */
  struct Irq_handler : L4::Irqep_t<Irq_handler>
  {
    void handle_irq() {}
  };

  l4_uint32_t rd(unsigned reg) { return _regs.read<l4_uint32_t>(reg); }
  void wr(unsigned reg, l4_uint32_t val) { _regs.write<l4_uint32_t>(val, reg); }

  /// Compute the values of the configuration registers.
  void setup_config();

  /// Reset the controller and set it up.
  void configure();

  /// Reset the controller and free a bus that a device holds.
  void recover();

  bool bus_busy() { return rd(Msr) & (Msr_mbf | Msr_bbf); }

  void reset_fifos() { wr(Mcr, Mcr_men | Mcr_rtf | Mcr_rrf); }
  void clear_flags() { wr(Msr, Msr_flags); }

  /// End of a wait, by the clock of the KIP.
  class Deadline
  {
  public:
    explicit Deadline(unsigned us) : _end(now_us() + us) {}

    bool passed() const { return now_us() >= _end; }

    unsigned left_us() const
    {
      l4_uint64_t now = now_us();
      return now < _end ? _end - now : 0;
    }

  private:
    static l4_uint64_t now_us() { return l4_kip_clock(l4_kip()); }

    l4_uint64_t _end;
  };

  /**
   * Sleep one polling interval unless the deadline passed.
   *
   * The caller checks the status after each sleep, also after the one that
   * reaches the deadline, so that an event in the last interval is not lost.
   *
   * \retval true   Slept one interval.
   * \retval false  The deadline passed.
   */
  bool poll_wait(Deadline const &dl)
  {
    if (dl.passed())
      return false;
    l4_usleep(Poll_interval_us);
    return true;
  }

  /**
   * Wait for one of the events in `mask`, or poll if there is no interrupt.
   * The caller has to check the status afterwards.
   *
   * \param mask  Events to wait for, as bits of MIER.
   * \param dl    End of the wait.
   *
   * \retval true   An event may have happened.
   * \retval false  Timeout.
   */
  bool wait_event(l4_uint32_t mask, Deadline const &dl);

  long push(l4_uint32_t word);
  long pop(l4_uint8_t *byte);
  long wait_stop();
  void abort_transfer();

  long transfer(l4_uint16_t addr, l4_uint8_t const *wbuf, unsigned wlen,
                l4_uint8_t *rbuf, unsigned rlen);

  L4drivers::Mmio_register_block<32> _regs;
  l4_addr_t _end = 0;
  L4::Cap<L4::Irq> _irq;
  Irq_handler _irq_handler;
  L4::Cap<L4::Icu> _icu;
  unsigned _irq_num = 0;
  bool _unmask_at_irq = false;
  unsigned _clock_hz = Default_clock_hz;
  unsigned _tx_depth = 4;
  l4_uint32_t _mcfgr1 = 0;
  l4_uint32_t _mcfgr2 = 0;
  l4_uint32_t _mccr0 = 0;
  unsigned _failed = 0;

  char const *_compatible[2] = {"fsl,imx95-lpi2c", "fsl,imx7ulp-lpi2c"};
};

void
Ctrl_lpi2c::setup_config()
{
  // Smallest prescaler for which the SCL period fits the 6 bit CLKLO field.
  unsigned prescale = 0;
  unsigned cycles;
  while (prescale < 7
         && ((_clock_hz >> prescale) / Bus_speed_hz) > 125)
    ++prescale;
  cycles = (_clock_hz >> prescale) / Bus_speed_hz;

  // SCL period = CLKLO + CLKHI + 3 cycles of the prescaled clock.
  unsigned clkhi = cycles > 3 + 2 ? (cycles - 3) / 2 : 1;
  unsigned clklo = cycles > 3 + clkhi ? cycles - 3 - clkhi : 3;
  unsigned sethold = clkhi < 2 ? 2 : clkhi;
  unsigned datavd = clkhi / 2 ? clkhi / 2 : 1;

  info().printf("Clock %u Hz, prescale %u: CLKLO %u, CLKHI %u, SETHOLD %u, "
                "DATAVD %u\n", _clock_hz, prescale, clklo, clkhi, sethold,
                datavd);

  _mcfgr1 = prescale & 7;
  _mccr0 = (clklo & 0x3f) | ((clkhi & 0x3f) << 8)
           | ((sethold & 0x3f) << 16) | ((datavd & 0x3f) << 24);

  /*
   * The glitch filters ignore spikes on SCL and SDA of up to
   * Glitch_filter_cycles cycles of the input clock (83 ns at 24 MHz).
   *
   * BBF is set by a START and cleared by a STOP. A START without a STOP, for
   * example from a glitch or from a transfer cut off by a reset, would keep
   * the bus busy forever. With the bus idle timeout the controller counts the
   * bus as idle once SCL and SDA stayed high for Bus_idle_us.
   */
  unsigned idle = (_clock_hz >> prescale) / 1000000 * Bus_idle_us;
  if (idle > Mcfgr2_busidle_max)
    idle = Mcfgr2_busidle_max;
  _mcfgr2 = idle | (Glitch_filter_cycles << Mcfgr2_filtscl_shift)
            | (Glitch_filter_cycles << Mcfgr2_filtsda_shift);
}

void
Ctrl_lpi2c::configure()
{
  /*
   * The software reset resets the master logic including the FIFOs. The
   * configuration registers can only be changed while the master is disabled.
   */
  wr(Mcr, Mcr_rst);
  wr(Mcr, 0);

  wr(Mcfgr1, _mcfgr1);
  wr(Mcfgr2, _mcfgr2);
  wr(Mccr0, _mccr0);
  wr(Mier, 0);
  // The transmit flag is set while the FIFO is not full, the receive flag as
  // soon as there is a byte.
  wr(Mfcr, (_tx_depth - 1) & 0xf);
  wr(Mcr, Mcr_men);
  clear_flags();
}

void
Ctrl_lpi2c::recover()
{
  configure();

  /*
   * A reset of the controller in the middle of a transfer can leave a device
   * in the middle of a byte it sends, holding SDA low. The device releases
   * SDA after at most nine SCL clocks: the rest of its byte and the
   * acknowledge bit. The address byte of a START gives these nine clocks: 8
   * bits and the acknowledge bit. The general call has only zero bits, so the
   * master does not lose the arbitration against the device. The STOP then
   * ends the transfer.
   */
  wr(Mtdr, Cmd_start | General_call);
  wr(Mtdr, Cmd_stop);
  Deadline dl(Poll_timeout_us);
  while (!(rd(Msr) & (Msr_sdf | Msr_errors)) && poll_wait(dl))
    ;

  // A general call that no device acknowledges stops the master with NDF.
  configure();
}

void
Ctrl_lpi2c::setup(L4Re::Util::Object_registry *registry)
{
  _tx_depth = 1u << (rd(Param) & 0xf);
  setup_config();
  configure();

  if (_irq.is_valid())
    L4Re::chkcap(registry->register_obj(&_irq_handler, _irq),
                 "Failed to bind the controller IRQ to the server thread.");

  info().printf("TX FIFO depth %u, %s\n", _tx_depth,
                _irq.is_valid() ? "interrupt driven" : "polling");
}

bool
Ctrl_lpi2c::wait_event(l4_uint32_t mask, Deadline const &dl)
{
  if (!_irq.is_valid())
    return poll_wait(dl);

  unsigned left = dl.left_us();
  if (!left)
    return false;

  // Enabling an event that already happened raises the interrupt at once.
  // The wait includes the unmask of the interrupt at the IRQ object.
  wr(Mier, mask);
  if (!_unmask_at_irq)
    _icu->unmask(_irq_num);
  l4_msgtag_t tag =
    _irq->receive(l4_timeout(L4_IPC_TIMEOUT_NEVER,
                             l4_timeout_from_us(left)));
  wr(Mier, 0);

  /*
   * Only the timeout ends the wait. After the interrupt or any other IPC error,
   * such as a canceled receive, the caller checks the status and waits again
   * until the deadline.
   */
  return l4_ipc_error(tag, l4_utcb()) != L4_IPC_RETIMEOUT;
}

/// Write one word into the transmit FIFO.
long
Ctrl_lpi2c::push(l4_uint32_t word)
{
  Deadline dl(Poll_timeout_us);
  while (true)
    {
      if (rd(Msr) & Msr_errors)
        return -L4_EIO;

      if ((rd(Mfsr) & 0xff) < _tx_depth)
        {
          wr(Mtdr, word);
          return L4_EOK;
        }

      if (!wait_event(Mier_tdie | Mier_errors, dl))
        return -L4_EIO;
    }
}

/// Read one byte from the receive FIFO.
long
Ctrl_lpi2c::pop(l4_uint8_t *byte)
{
  Deadline dl(Poll_timeout_us);
  while (true)
    {
      l4_uint32_t v = rd(Mrdr);
      if (!(v & Mrdr_rxempty))
        {
          *byte = v & 0xff;
          return L4_EOK;
        }

      // The receive FIFO is empty, RDF is set with the next byte.
      if (rd(Msr) & Msr_errors)
        return -L4_EIO;

      if (!wait_event(Mier_rdie | Mier_errors, dl))
        return -L4_EIO;
    }
}

/// Wait until the stop condition was sent.
long
Ctrl_lpi2c::wait_stop()
{
  Deadline dl(Poll_timeout_us);
  while (true)
    {
      l4_uint32_t msr = rd(Msr);
      if (msr & Msr_errors)
        return -L4_EIO;

      if (msr & Msr_sdf)
        return L4_EOK;

      if (!wait_event(Mier_sdie | Mier_errors, dl))
        return -L4_EIO;
    }
}

/// Bring the bus back to idle after an error.
void
Ctrl_lpi2c::abort_transfer()
{
  l4_uint32_t msr = rd(Msr);
  if (!_failed++)
    warn().printf("Transfer failed: MSR 0x%x\n", msr);

  reset_fifos();
  clear_flags();

  // A NAK or lost arbitration leaves the bus owned by the master.
  if (bus_busy())
    {
      wr(Mtdr, Cmd_stop);
      Deadline dl(Poll_timeout_us);
      while (!(rd(Msr) & Msr_sdf) && wait_event(Mier_sdie, dl))
        ;
    }

  if (bus_busy())
    recover();
  else
    configure();
}

long
Ctrl_lpi2c::transfer(l4_uint16_t addr, l4_uint8_t const *wbuf, unsigned wlen,
                     l4_uint8_t *rbuf, unsigned rlen)
{
  if (!wlen && !rlen)
    return -L4_EINVAL;

  trace().printf("Transfer to 0x%x: %u bytes write, %u bytes read\n", addr,
                 wlen, rlen);

  Deadline dl(Busy_timeout_us);
  while (bus_busy())
    if (!poll_wait(dl))
      {
        recover();
        if (bus_busy())
          {
            if (!_failed++)
              warn().printf("Bus busy\n");
            return -L4_EBUSY;
          }
      }

  reset_fifos();
  clear_flags();

  long err = L4_EOK;
  if (wlen)
    {
      err = push(Cmd_start | ((addr << 1) & 0xfe));
      for (unsigned i = 0; err >= 0 && i < wlen; ++i)
        err = push(Cmd_tx_data | wbuf[i]);
    }

  if (err >= 0 && rlen)
    {
      err = push(Cmd_start | ((addr << 1) & 0xfe) | 1);
      for (unsigned done = 0; err >= 0 && done < rlen;)
        {
          unsigned chunk = rlen - done;
          if (chunk > Max_rx_chunk)
            chunk = Max_rx_chunk;

          err = push(Cmd_rx_data | (chunk - 1));
          for (unsigned i = 0; err >= 0 && i < chunk; ++i)
            err = pop(&rbuf[done + i]);
          done += chunk;
        }
    }

  if (err >= 0)
    err = push(Cmd_stop);
  if (err >= 0)
    err = wait_stop();

  if (err < 0)
    {
      abort_transfer();
      return err;
    }

  clear_flags();
  if (_failed)
    {
      warn().printf("Transfers work again, %u failed\n", _failed);
      _failed = 0;
    }
  return L4_EOK;
}

bool
Ctrl_lpi2c::probe(L4::Cap<L4vbus::Vbus> vbus, L4::Cap<L4::Icu> icu)
{
  L4vbus::Device dev;
  l4vbus_device_t devinfo;

  bool matched = false;
  for (char const *c : _compatible)
    if (find_compatible(c, vbus, dev, devinfo))
      {
        matched = true;
        break;
      }

  if (!matched)
    return false;

  info().printf("Found a %s device.\n", name());

  l4_addr_t base = 0;
  for (unsigned i = 0; i < devinfo.num_resources; ++i)
    {
      l4vbus_resource_t res;
      L4Re::chksys(dev.get_resource(i, &res), "Get vbus device resources");

      if (res.type == L4VBUS_RESOURCE_MEM)
        alloc_mem_resource(vbus, res, base, _end, info());
      else if (res.type == L4VBUS_RESOURCE_IRQ && !_irq.is_valid())
        {
          alloc_irq_resource(icu, res, _irq, info(), _unmask_at_irq);
          _icu = icu;
          _irq_num = res.start;
        }
      else if (res.type == L4VBUS_RESOURCE_CLOCK)
        _clock_hz = res.start;
    }

  if (!base)
    {
      warn().printf("No MMIO resource found.\n");
      return false;
    }

  _regs.set_base(base);
  info().printf("MMIO resource [0x%lx, 0x%lx], IRQ %s, clock %u Hz\n", base,
                _end, _irq.is_valid() ? "yes" : "no", _clock_hz);

  return true;
}

} // namespace Lpi2c
