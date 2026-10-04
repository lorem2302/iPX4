/************************************************************/
/*    NAME: David Battle                                    */
/*    ORGN: Mission Systems Pty Ltd                         */
/*    (based on ArduSubComms by Muthukumaran Chandrasekaran)*/
/*    FILE: PX4.cpp                                         */
/*    DATE: 14 Dec 2018                                     */
/************************************************************/

#include <iterator>
#include "MBUtils.h"
#include "mavlink.h"
#include "PX4.h"

#define BUFFER_LENGTH_PX4 (1024) // 279 is max mavlink2 message size, originariamente 60
#define BUFFER_LENGTH_QGC (1024)

//In generale ricevo (receive_from) da endpoint, mando a socket (send_to)

using namespace std;
using namespace boost::asio;

//---------------------------------------------------------
// Constructor

PX4::PX4()
{
  m_udp_mode         = true; // Default to SITL (via UDP)
  m_udp_host         = "127.0.0.1";
  m_udp_port         = "14540"; // PX4 SITL offboard control
  m_serial_name      = "/dev/ttyUSB0";
  m_serial_baud      = 115200;
  m_transmit_to_QGC  = false;
  m_udp_dest         = "192.168.1.114";
  m_udp_dest_port    = "14550";
  m_serial_name_dest = "/dev/ttyUSB0";
  m_serial_baud_dest = 115200;

  // Allocate Mavlink message buffer
  m_buf_PX4 = new unsigned char [BUFFER_LENGTH_PX4];
  m_buf_QGC = new unsigned char[BUFFER_LENGTH_QGC];
}

//---------------------------------------------------------
// Destructor

PX4::~PX4()
{
}

//---------------------------------------------------------
// Procedure: OnNewMail

bool PX4::OnNewMail(MOOSMSG_LIST &NewMail)
{
  MOOSMSG_LIST::iterator p;
  for(p=NewMail.begin(); p!=NewMail.end(); p++) {
    CMOOSMsg &msg = *p;
    string key    = msg.GetKey();

    if (key == "MAVLINK_TRANSMIT") {

      size_t length = p->GetBinaryDataSize();
      memcpy(m_buf_PX4, p->GetBinaryData(), length);

      if (m_udp_mode) {

        // Send binary Mavlink message via UDP
        boost::system::error_code ecPX4tx;
        m_udp_PX4->send_to(buffer(m_buf_PX4, length), m_PX4_endpoint, 0, ecPX4tx);
      } else {

        // Send binary Mavlink message via serial
        write(*m_serial, buffer(m_buf_PX4, length));
      }
    }
  }

  return(true);
}

//---------------------------------------------------------
// Procedure: OnConnectToServer

bool PX4::OnConnectToServer()
{
   RegisterVariables();
   return(true);
}

//---------------------------------------------------------
// Procedure: Iterate()
//            happens AppTick times per second

bool PX4::Iterate()
{
    size_t NbytesPX4 = 0;
    size_t NbytesQGC = 0;
    boost::system::error_code ecPX4rx;

    try {

        // Read Mavlink messages here in a loop
        // We'll need to iterate fairly quickly...
        if (m_udp_mode) {

            // Read from udp endpoint
            NbytesPX4 = m_udp_PX4->receive_from(buffer(m_buf_PX4, BUFFER_LENGTH_PX4), m_PX4_endpoint, 0, ecPX4rx); //RICEVO DA PX4
            // Publish received Mavlink message (only if something was actually received)
            if (NbytesPX4 > 0 && !ecPX4rx) {
                Notify("MAVLINK_RECEIVE", m_buf_PX4, NbytesPX4);
            }
        }
        else {

            // Read from serial port
            NbytesPX4 = read(*m_serial, buffer(m_buf_PX4, BUFFER_LENGTH_PX4));
        }

        // Transmit Mavlink messages to QGC, transmit Mavlink messages from QGC to PX4
        if (m_udp_mode && m_transmit_to_QGC) {

            // Send binary Mavlink message via UDP to QGC
            if (NbytesPX4 > 0 && !ecPX4rx) {
                m_udp_QGC->send_to(buffer(m_buf_PX4, NbytesPX4), m_QGC_rcvendpoint); //INVIO A QGC I MESSAGGI RICEVUTI DA PX4, 0: nessuna opzione speciale (flag), ec: contenitore errore
            }

            // Read from QGC udp, messaggi di risposta
            boost::system::error_code ecQGCrx;
            NbytesQGC = m_udp_QGC->receive_from(
                buffer(m_buf_QGC, BUFFER_LENGTH_QGC), m_QGC_sndendpoint, 0, ecQGCrx); //RICEVO DA QGC

            boost::system::error_code ecPX4tx;
            // Send binary Mavlink message via UDP to PX4
            if (NbytesQGC > 0 && !ecQGCrx) {
                m_udp_PX4->send_to(buffer(m_buf_QGC, NbytesQGC), m_PX4_endpoint, 0, ecPX4tx); //INVIO A PX4 I MESSAGGI RICEVUTI DA QGC
            }
        }
        else if (!m_udp_mode && m_transmit_to_QGC) {

            // Send binary Mavlink message via serial to QGC
            write(*m_serial_dest, buffer(m_buf_PX4, NbytesPX4));

            // Read from QGC serial port
            NbytesQGC = read(*m_serial_dest, buffer(m_buf_QGC, BUFFER_LENGTH_QGC));

            // Send binary Mavlink message via serial to PX4
            write(*m_serial, buffer(m_buf_QGC, NbytesQGC));
        }
    }
    catch (std::exception& e) {

        std::cerr << e.what() << std::endl;

    }

  return(true);
}

//---------------------------------------------------------
// Procedure: OnStartUp()
//            happens before connection is open

bool PX4::OnStartUp()
{
  SetAppFreq(200);
  SetIterateMode(REGULAR_ITERATE_AND_COMMS_DRIVEN_MAIL);

  list<string> sParams;
  m_MissionReader.EnableVerbatimQuoting(false);

  if(m_MissionReader.GetConfiguration(GetAppName(), sParams)) {

    list<string>::iterator p;

    for(p=sParams.begin(); p!=sParams.end(); p++) {

      string original_line = *p;
      string param = stripBlankEnds(toupper(biteString(*p, '=')));
      string value = stripBlankEnds(*p);
      double dval  = atof(value.c_str());
      bool   bval  = (strcasecmp (value.c_str(), "TRUE") == 0 || dval != 0);

      if (param == "UDP_MODE") {
        cout << "UDP_MODE = " << bval << endl;
        m_udp_mode = bval;
      }
      else if (param == "UDP_HOST") {
        cout << "UDP_HOST = " << value << endl;
        m_udp_host = value;
      }
      else if (param == "UDP_PORT") {
        cout << "UDP_PORT = " << value << endl;
        m_udp_port = value;
      }
      else if (param == "SERIAL_NAME") {
        cout << "SERIAL_NAME = " << value << endl;
        m_serial_name = value;
      }
      else if (param == "SERIAL_BAUD") {
        cout << "SERIAL_BAUD = " << dval << endl;
        m_serial_baud = dval;
      }
      // Trasmissione diretta dei messaggi di PX4 a QGC
      else if (param == "TRANSMIT_TO_QGC") {
        cout << "TRANSMIT_TO_QGC = " << bval << endl;
        m_transmit_to_QGC = bval;
      }
      else if (param == "UDP_DEST") {
        cout << "UDP_DEST = " << value << endl;
        m_udp_dest = value;
      }
      else if (param == "UDP_DEST_PORT") {
        cout << "UDP_DEST_PORT = " << value << endl;
        m_udp_dest_port = value;
      }
      else if (param == "SERIAL_NAME_DEST") {
          cout << "SERIAL_NAME_DEST = " << value << endl;
          m_serial_name_dest = value;
      }
      else if (param == "SERIAL_BAUD_DEST") {
          cout << "SERIAL_BAUD_DEST = " << value << endl;
          m_serial_baud_dest = dval;
      }
    }
  }

  if (m_udp_mode) {

    // Setup a UDP socket with the specified endpoint
    m_udp_PX4 = boost::shared_ptr<udp::socket>( //APRO UN SOCKET DA PX4 A MOOS
        new udp::socket(io_context, udp::endpoint(udp::v4(), atoi(m_udp_port.c_str())))); //ascolta tutte le interfacce di rete sulla porta specificata, udp::v4()
    m_udp_PX4->non_blocking(true);

    if (m_transmit_to_QGC) {
        m_QGC_rcvendpoint = udp::endpoint(ip::address::from_string(m_udp_dest), atoi(m_udp_dest_port.c_str()));
        m_udp_QGC = boost::shared_ptr<udp::socket>(new udp::socket(io_context));
        m_udp_QGC->open(udp::v4());
        m_udp_QGC->non_blocking(true);
    }

  } else {

    // Setup a serial port with the given device name and baudrate
    m_serial = boost::shared_ptr<serial_port>(new serial_port(io_context, m_serial_name));
    m_serial->set_option(serial_port_base::baud_rate(m_serial_baud));

    if (m_transmit_to_QGC) {
        m_serial_dest = boost::shared_ptr<serial_port>(new serial_port(io_context, m_serial_name_dest));
        m_serial_dest->set_option(serial_port_base::baud_rate(m_serial_baud_dest));
    }
  }

  RegisterVariables();
  return(true);
}

//---------------------------------------------------------
// Procedure: RegisterVariables

void PX4::RegisterVariables()
{
  Register("MAVLINK_TRANSMIT", 0.0);
}
