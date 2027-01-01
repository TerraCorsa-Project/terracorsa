<?xml version='1.0' encoding='UTF-8'?>
<!-- Hand-written tn-ro:NumberOfLanes collection: the free-standing objects a network can publish
     instead of inlining the lanes in the road link. -->
<wfs:FeatureCollection xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
  xmlns:wfs="http://www.opengis.net/wfs/2.0"
  xmlns:gml="http://www.opengis.net/gml/3.2"
  xmlns:net="http://inspire.ec.europa.eu/schemas/net/4.0"
  xmlns:base="http://inspire.ec.europa.eu/schemas/base/3.3"
  xmlns:tn="http://inspire.ec.europa.eu/schemas/tn/4.0"
  xmlns:tn-ro="http://inspire.ec.europa.eu/schemas/tn-ro/4.0"
  xmlns:xlink="http://www.w3.org/1999/xlink"
  timeStamp="2026-01-01T00:00:00Z" numberMatched="3" numberReturned="3">
  <wfs:member>
    <tn-ro:NumberOfLanes gml:id="TN-RO_NUMBEROFLANES_NCAR_VI500000000002">
      <net:networkRef>
        <net:LinkReference>
          <net:element xlink:href="https://example.invalid/wfs?ID=TN-RO_ROADLINK_VIAL_TR500000000002#TN-RO_ROADLINK_VIAL_TR500000000002"/>
          <net:applicableDirection xlink:href="http://inspire.ec.europa.eu/codelist/LinkDirectionValue/bothDirections"/>
        </net:LinkReference>
      </net:networkRef>
      <net:inspireId>
        <base:Identifier>
          <base:localId>NCAR_VI500000000002</base:localId>
          <base:namespace>TEST</base:namespace>
        </base:Identifier>
      </net:inspireId>
      <tn-ro:direction xlink:href="https://inspire.ec.europa.eu/codelist/LinkDirectionValue/bothDirections"/>
      <tn-ro:minMaxNumberOfLanes xsi:nil="true" nilReason="other:unpopulated"/>
      <tn-ro:numberOfLanes>1</tn-ro:numberOfLanes>
    </tn-ro:NumberOfLanes>
  </wfs:member>
  <wfs:member>
    <tn-ro:NumberOfLanes gml:id="TN-RO_NUMBEROFLANES_NCAR_VI500000000003">
      <net:networkRef>
        <net:LinkReference>
          <net:element xlink:href="https://example.invalid/wfs?ID=TN-RO_ROADLINK_VIAL_TR500000000003#TN-RO_ROADLINK_VIAL_TR500000000003"/>
          <net:applicableDirection xlink:href="http://inspire.ec.europa.eu/codelist/LinkDirectionValue/inDirection"/>
        </net:LinkReference>
      </net:networkRef>
      <tn-ro:direction xlink:href="https://inspire.ec.europa.eu/codelist/LinkDirectionValue/inDirection"/>
      <tn-ro:numberOfLanes>2</tn-ro:numberOfLanes>
    </tn-ro:NumberOfLanes>
  </wfs:member>
  <wfs:member>
    <tn-ro:NumberOfLanes gml:id="TN-RO_NUMBEROFLANES_NCAR_VI500000000004">
      <net:networkRef>
        <net:LinkReference>
          <net:element xlink:href="https://example.invalid/wfs?ID=TN-RO_ROADLINK_VIAL_TR500000000003#TN-RO_ROADLINK_VIAL_TR500000000003"/>
          <net:applicableDirection xlink:href="http://inspire.ec.europa.eu/codelist/LinkDirectionValue/inDirection"/>
        </net:LinkReference>
      </net:networkRef>
      <tn-ro:direction xlink:href="https://inspire.ec.europa.eu/codelist/LinkDirectionValue/inDirection"/>
      <tn-ro:numberOfLanes>1</tn-ro:numberOfLanes>
    </tn-ro:NumberOfLanes>
  </wfs:member>
</wfs:FeatureCollection>
