/*
 * Copyright (c) 2019, Systems Group, ETH Zurich
 * Copyright (c) 2016, Xilinx, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "../axi_utils.hpp"
#include "../interfaces.hpp"

// Lookup of the MAC address of an IP address. If the address is not in the
// table yet, the ARP request is sent from the interface given here (the one
// the packet that needs the address leaves from).
struct arpTableRequest
{
	ap_uint<32>	ipAddress;
	ifId_t		ifId;
	arpTableRequest()
		:ipAddress(0), ifId(0) {}
	arpTableRequest(ap_uint<32> ipAddress, ifId_t ifId)
			:ipAddress(ipAddress), ifId(ifId) {}
};

struct arpTableReply
{
	ap_uint<48>	macAddress;
	bool		hit;
	arpTableReply()
		:macAddress(0), hit(false) {}
	arpTableReply(ap_uint<48> macAdd, bool hit)
			:macAddress(macAdd), hit(hit) {}
};

template <int WIDTH>
void mac_ip_encode( hls::stream<net_axis<WIDTH> >&			dataIn,
					hls::stream<arpTableReply>&		arpTableIn,
					hls::stream<net_axis<WIDTH> >&			dataOut,
					hls::stream<arpTableRequest>&	arpTableOut,
					ifMacAddresses				myMacAddress,
					ifIpAddresses				myIpAddress,
					ap_uint<32>					regSubNetMask,
					ap_uint<32>					regDefaultGateway);
