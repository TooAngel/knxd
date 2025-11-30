/*
    EIBD eib bus access and management daemon
    Copyright (C) 2005-2011 Martin Koegler <mkoegler@auto.tuwien.ac.at>

    cEMI support for USB
    Copyright (C) 2013 Meik Felser <felser@cs.fau.de>

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program; if not, write to the Free Software
    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
*/

#include "cemi.h"
#include "emi.h"

unsigned int
CEMIDriver::maxPacketLen() const
{
  return 50;
}

CEMIDriver::CEMIDriver (LowLevelIface* c, IniSectionPtr& s, LowLevelDriver *i) : EMI_Common(c,s,i)
{
  t->setAuxName("CEMI");
  sendLocal_done.set<CEMIDriver,&CEMIDriver::sendLocal_done_cb>(this);
  reset_timer.set<CEMIDriver,&CEMIDriver::reset_timer_cb>(this);
  init_step = 0;
  
  // Read address from config - format: X.Y.Z in "addr" key
  // Try the USB section first, then fallback (typically set via main section)
  std::string addrStr = cfg->value("addr", "");
  if (addrStr.empty())
    {
      // Default to 1.1.100 if not set
      usb_addr = (1 << 12) | (1 << 8) | 100;
      TRACEPRINTF(t, 1, "USB interface address not configured, using default 1.1.100");
    }
  else
    {
      int a, b, c;
      if (sscanf(addrStr.c_str(), "%d.%d.%d", &a, &b, &c) == 3)
        {
          usb_addr = ((a & 0x0f) << 12) | ((b & 0x0f) << 8) | (c & 0xff);
          TRACEPRINTF(t, 1, "USB interface address configured: %s", addrStr.c_str());
        }
      else
        {
          usb_addr = (1 << 12) | (1 << 8) | 100;
          TRACEPRINTF(t, 1, "Invalid USB interface address format, using default 1.1.100");
        }
    }
}

void
CEMIDriver::sendLocal_done_cb(bool success)
{
  if (!success || sendLocal_done_next == N_bad)
    {
      stopped(true);
      LowLevelFilter::stopped(true);
    }
  else if (sendLocal_done_next == N_down)
    LowLevelFilter::stopped(false);
  else if (sendLocal_done_next == N_up)
    LowLevelFilter::started();
  else if (sendLocal_done_next == N_reset)
    EMI_Common::started();
}

void CEMIDriver::cmdEnterMonitor()
{
  stop(true);
}
void CEMIDriver::cmdLeaveMonitor()
{
  stop(true);
}
void CEMIDriver::cmdOpen()
{
  LowLevelDriver::started();
}
void CEMIDriver::cmdClose()
{
  LowLevelDriver::stop(false);
}

void CEMIDriver::started()
{
  sent_comm_mode = false;
  after_reset = true;
  init_step = 0;
  reset_timer.start(3.0, 0);  // Timeout for multi-step init
  sendReset();
}

void CEMIDriver::reset_timer_cb(ev::timer &, int)
{
  ERRORPRINTF(t, E_ERROR | 44, "reset timed out at init_step %d", init_step);
  stop(true);
}

void CEMIDriver::do_send_Next()
{
  if (after_reset)
    {
      // Step 0: Set comm mode to Data Link Layer
      if (init_step == 0)
        {
          init_step = 1;

          // Set the comm mode to "Data Link Layer" (0x00)
          CArray set_comm_mode;
          set_comm_mode.resize (8);
          set_comm_mode[0] = 0xf6; // Message Code (MC), M_PropWrite.req
          // Interface Object Type = cEMI Server Object
          set_comm_mode[1] = 0x00; // IOTH
          set_comm_mode[2] = 0x08; // IOTL
          set_comm_mode[3] = 0x01; // Object Instance (OI)
          set_comm_mode[4] = 0x34; // Property ID (PID), PID_COMM_MODE (52)
          // number of elements (NoE) = 0x1
          // start index (SIx) = 0x001
          set_comm_mode[5] = 0x10; // NoE, SIx
          set_comm_mode[6] = 0x01; // SIx
          set_comm_mode[7] = 0x00; // Data (0x00 is "Data Link Layer")
          send_Data (set_comm_mode);
        }
      // Step 1: Set subnet address (area.line portion of individual address)
      else if (init_step == 1)
        {
          init_step = 2;
          
          uint8_t subnet = (usb_addr >> 8) & 0xFF;  // area.line = high byte
          
          TRACEPRINTF(t, 1, "Setting USB interface subnet address to %d.%d (0x%02X)", 
                      (subnet >> 4) & 0xF, subnet & 0xF, subnet);
          
          // M_PropWrite.req to Device Object (0x0000), PID_SUBNET_ADDR (0x39)
          CArray set_subnet;
          set_subnet.resize(8);
          set_subnet[0] = 0xf6; // M_PropWrite.req
          set_subnet[1] = 0x00; // Object Type High (Device Object)
          set_subnet[2] = 0x00; // Object Type Low
          set_subnet[3] = 0x01; // Object Instance
          set_subnet[4] = 0x39; // PID_SUBNET_ADDR (57)
          set_subnet[5] = 0x10; // NoE=1, SIx high
          set_subnet[6] = 0x01; // SIx low
          set_subnet[7] = subnet; // Data
          send_Data(set_subnet);
        }
      // Step 2: Set device address (device portion of individual address)
      else if (init_step == 2)
        {
          init_step = 3;
          
          uint8_t device = usb_addr & 0xFF;  // device = low byte
          
          TRACEPRINTF(t, 1, "Setting USB interface device address to %d (0x%02X)", device, device);
          
          // M_PropWrite.req to Device Object (0x0000), PID_DEVICE_ADDR (0x3A)
          CArray set_device;
          set_device.resize(8);
          set_device[0] = 0xf6; // M_PropWrite.req
          set_device[1] = 0x00; // Object Type High (Device Object)
          set_device[2] = 0x00; // Object Type Low
          set_device[3] = 0x01; // Object Instance
          set_device[4] = 0x3A; // PID_DEVICE_ADDR (58)
          set_device[5] = 0x10; // NoE=1, SIx high
          set_device[6] = 0x01; // SIx low
          set_device[7] = device; // Data
          send_Data(set_device);
        }
      // Step 3: Done, signal started
      else
        {
          after_reset = false;
          reset_timer.stop();
          TRACEPRINTF(t, 1, "USB interface initialization complete with address %d.%d.%d",
                      (usb_addr >> 12) & 0xF, (usb_addr >> 8) & 0xF, usb_addr & 0xFF);
          EMI_Common::started();
        }
    }
  else
    EMI_Common::do_send_Next();
}

const uint8_t *
CEMIDriver::getIndTypes() const
{
  static const uint8_t indTypes[] = { 0x2E, 0x29, 0x2B };
  return indTypes;
}
